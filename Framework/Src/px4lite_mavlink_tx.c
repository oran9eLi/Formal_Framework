/**
 * @file px4lite_mavlink_tx.c
 * @brief 将一致的 Framework topic 转换为 MAVLink 遥测帧。
 *
 * @details
 * CommTask 是本文件唯一调用者。消息逐字段编码后交给LoRa或独立UART6出口，
 * 不允许直接发送C结构体内存。LoRa返回OK仅表示进入缓冲；UART6成功也不代表Pi收到。
 */

#include "px4lite_mavlink_tx.h"
#include "px4lite_lora_lab.h"
#include "px4lite_gnss_uplink.h"
#include "px4lite_gnss_raw_uplink.h"
#include "px4lite_bmi088_uplink.h"

#include <limits.h>
#include <string.h>

#include "px4lite_config.h"
#include "px4lite_command.h"
#include "px4lite_control.h"
#include "px4lite_alarm.h"
#include "px4lite_identity.h"
#include "px4lite_local_msglog.h"
#include "px4lite_modules.h"
#include "px4lite_platform.h"
#include "px4lite_remoteid_tx.h"
#include "px4lite_rpi_baud_switch.h"
#include "px4lite_rpi_h1_echo.h"
#include "px4lite_time.h"
#include "px4lite_topics.h"

#if defined(__CC_ARM)
#define MAVLINK_ALIGNED_FIELDS   0
#define MAVLINK_COMM_NUM_BUFFERS 1
#pragma diag_suppress 66
#endif

#include "common/mavlink.h"

#if defined(__CC_ARM)
#pragma diag_default 66
#endif

typedef Px4Lite_Result_t (*MavTx_EncodeFn_t)(uint32_t now_ms);
typedef void (*MavTx_SuccessHook_t)(void);

#define MAV_TX_SCOPE_ALWAYS    0U
#define MAV_TX_SCOPE_STANDARD  1U
#define MAV_TX_SCOPE_EXTENSION 2U
#define MAV_TX_DEG100_TO_RAD   (3.14159265358979323846f / 18000.0f)

/*
 * 发送目标：同一批遥测编码器被 LoRa 出口与 RPi 出口两趟复用。编码函数内部按本标志
 * 决定 MavTx_SendPrepared 把帧发给谁，凡"按目标独立推进"的编码器状态(分片游标、
 * 去重序号)都以本标志为下标分成两份，两条链路各自独立调度、互不串扰。
 */
#define MAV_TX_TARGET_LORA     0U
#define MAV_TX_TARGET_RPI      1U
#define MAV_TX_TARGET_COUNT    2U

/* 待发 COMMAND_ACK 按来源链路分槽：两条链路各自持有一条待发应答，互不覆盖。
   共用单槽时，一条链路的应答会被另一条链路的新命令挤掉，表现为应答凭空丢失。 */
#define MAV_TX_ACK_SLOT_LORA   0U
#define MAV_TX_ACK_SLOT_RPI    1U
#define MAV_TX_ACK_SLOT_COUNT  2U
#define MAV_TX_LORA_CHANNEL    MAVLINK_COMM_0

/**
 * @brief LoRa/MAVLink 外发数据目录项。
 * @details
 * 目录只描述调度属性，不保存外设大数据。每个编码函数按需读取一个同源快照，
 * 单周期最多提交一帧，避免半双工 LoRa 和 comm 任务栈被大包拖垮。
 */
typedef struct {
  const char *name;                /**< 数据项名称，用于调试和后续审查。 */
  uint8_t enabled;                 /**< 使能开关，0 表示跳过该项。 */
  uint32_t period_ms;              /**< 发送周期，单位：ms。 */
  uint32_t message_id;             /**< MAVLink message id。 */
  uint32_t *next_ms;               /**< 下一次允许发送时间，单位：ms。 */
  uint32_t *success_count;         /**< 成功提交计数指针。 */
  MavTx_EncodeFn_t encode;         /**< 编码并提交一帧的函数。 */
  MavTx_SuccessHook_t on_success;  /**< 成功提交后的可选状态推进回调。 */
  uint8_t scope;
} MavTx_Item_t;


typedef struct {
  uint8_t valid;
  uint8_t result;
  uint8_t target_system;
  uint8_t target_component;
  uint16_t command;
} MavTx_PendingAck_t;

static uint8_t s_lab_group_active,s_lab_group_part,s_lab_group_end;
static Px4Lite_LabData_t s_lab_group_data;
static uint32_t s_lab_group_ms,s_next_basic_id_ms;
static Px4Lite_SensorGnss_t s_lab_gnss;
static Px4Lite_VehicleNavigation_t s_lab_navigation;
static Px4Lite_BatteryStatus_t s_lab_battery[2];
static Px4Lite_SensorBaro_t s_lab_baro;
static mavlink_message_t s_message;
/* 所有者：仅 CommTask。LoRa 驱动会先复制该缓冲区，再允许调用者复用。 */
static uint8_t s_frame[MAVLINK_MAX_PACKET_LEN];
static Px4Lite_MavlinkTxStats_t s_stats;

static uint32_t s_next_heartbeat_ms;
static uint32_t s_next_sys_status_ms;
static MavTx_PendingAck_t s_pending_ack[MAV_TX_ACK_SLOT_COUNT];
#if PX4LITE_ENABLE_CNS_CONTROL
#if PX4LITE_CNS_ACK_QUEUE_DEPTH < 2U || PX4LITE_CNS_ACK_QUEUE_DEPTH > 32U
#error "CNS ACK queue depth must be within 2..32"
#endif
/** @brief comm任务独占的CNS受理应答；不复用旧单槽，不覆盖已受理应答。 */
typedef struct {
  uint32_t token; /**< Control动作令牌；仅接受项非0，成功发送后释放执行门禁。 */
  uint32_t queued_ms; /**< 接收/排队时刻，单位真实ms；过期不发送迟到受理。 */
  uint16_t command; /**< 原请求命令号。 */
  uint8_t result; /**< MAV_RESULT，0～4。 */
  uint8_t reason; /**< CNS细分原因，0～5。 */
  uint8_t target_system; /**< Pi来源的动态系统号，目标组件固定191。 */
} MavTx_CnsAck_t;
static MavTx_CnsAck_t s_cns_ack[PX4LITE_CNS_ACK_QUEUE_DEPTH];
static uint8_t s_cns_ack_read, s_cns_ack_write, s_cns_ack_count;
static uint32_t s_cns_ack_overflow, s_cns_ack_expired; /**< 队满/过期诊断累计值，不代表成功回执。 */
#endif
/* 按目标(LoRa/RPi)分离的去重序号与分片游标：两条链路各自独立调度，不能共用一份，
   否则一条链路发过之后另一条会被去重/分片状态误判为"已发"而漏帧(GPS/姿态/电池等
   曾因共用 s_stats 里的序号，被先跑的 LoRa 趟消费掉，RPi 趟永远拿不到)。 */
static uint32_t s_last_gps_sequence[MAV_TX_TARGET_COUNT];
static uint32_t s_last_detail_sequence[MAV_TX_TARGET_COUNT];
static uint32_t s_last_attitude_sequence[MAV_TX_TARGET_COUNT];
static uint32_t s_last_battery_sequence[MAV_TX_TARGET_COUNT];
static uint32_t s_last_battery2_sequence[MAV_TX_TARGET_COUNT];
static uint8_t s_motor_pair_part[MAV_TX_TARGET_COUNT];
static uint8_t s_module_state_part[MAV_TX_TARGET_COUNT];
static uint8_t s_tx_enabled;
/* 当前发送目标(MAV_TX_TARGET_*)：由各发送趟在调用编码器前设置，MavTx_SendPrepared 据此路由。 */
static uint8_t s_send_target;

#if PX4LITE_ENABLE_RPI_MAVLINK
/* RPi 链路独立发送序号。发送侧不启用第二个 MAVLink 全局通道 buffer，避免挤占 SRAM。 */
static uint8_t s_rpi_tx_seq;
static uint32_t s_next_rpi_lorastat_ms;
static uint32_t s_next_rpi_loratx_ms;
static uint32_t s_next_rpi_lorarx_ms;
static uint32_t s_next_rpi_ridstat_ms;
static uint32_t s_next_rpi_alarm_ms;
static uint32_t s_next_rpi_log_ms;
static uint32_t s_rpi_lorastat_count;
static uint32_t s_rpi_loratx_count;
static uint32_t s_rpi_lorarx_count;
static uint32_t s_rpi_ridstat_count;
static uint32_t s_rpi_alarm_count;
static uint32_t s_rpi_log_count;
static uint8_t s_rpi_catalog_index;
static uint8_t s_rpi_extra_turn; /**< BMI启用时旧四路加BMI第五路；每轮至多一次UART提交。 */
#if PX4LITE_ENABLE_RPI_BMI088_UPLINK
#define MAV_TX_RPI_LANE_COUNT 5U
#else
#define MAV_TX_RPI_LANE_COUNT 4U
#endif
#endif

#define MAV_TX_MOTOR_PAIR_COUNT     2U
#define MAV_TX_MOTOR_URGENT_FRAMES  4U

/**
 * @brief 使用回绕安全差值判断一个毫秒截止时间是否到期。
 */
static uint8_t MavTx_TimeReached(uint32_t now_ms, uint32_t deadline_ms)
{
  return ((int32_t)(now_ms - deadline_ms) >= 0) ? 1U : 0U;
}

/**
 * @brief 返回编码器使用的 MAVLink channel。
 * @details 发送侧只保留一个 MAVLink 全局通道 buffer 以节省 SRAM。RPi 帧在
 * MavTx_SendRpiExclusive() 内回退 COMM_0 序号并重贴 RPi 独立序号。
 */
static mavlink_channel_t MavTx_Channel(void)
{
  return MAV_TX_LORA_CHANNEL;
}

static uint16_t MavTx_PackAlarmTable(uint8_t ver, uint32_t now_ms, uint8_t *out, uint16_t cap);

static uint32_t MavTx_ItemPeriodMs(const MavTx_Item_t *item, uint32_t now_ms)
{
  (void)now_ms;
  if (item == 0) { return PX4LITE_MAVLINK_RETRY_PERIOD_MS; }
  return item->period_ms;
}

static uint8_t MavTx_ItemAllowed(const MavTx_Item_t *item, uint32_t now_ms)
{
  (void)now_ms;
  if (item == 0) { return 0U; }
  if ((item->scope == MAV_TX_SCOPE_EXTENSION) && (PX4LITE_MAVLINK_ENABLE_NAMED_VALUE_EXTENSIONS == 0U)) { return 0U; }
  return 1U;
}

#if PX4LITE_ENABLE_RPI_MAVLINK
/**
 * @brief Pi出口政策最后防线；不改变LoRa/硬件RemoteID原帧，也不关闭本地测量。
 * @details 同时检查复用编码器与公开镜像入口，防止误开typed宏或直接镜像绕过目录。
 */
static uint8_t MavTx_RpiMessageAllowed(const mavlink_message_t *msg)
{
  const uint8_t *payload=(const uint8_t *)_MAV_PAYLOAD(msg);
  if(msg->msgid==MAVLINK_MSG_ID_TUNNEL && msg->len>=2U){
    uint16_t type=(uint16_t)((uint16_t)payload[0]|((uint16_t)payload[1]<<8U));
    if(type>=PX4LITE_GNSS_UPLINK_NAV_TYPE && type<=PX4LITE_GNSS_UPLINK_LINK_TYPE && (!PX4LITE_RPI_GNSS_PARSED_TX_ENABLE || !PX4LITE_ENABLE_RPI_GNSS_UPLINK)){return 0U;}
    if(type==PX4LITE_GNSS_RAW_UPLINK_STATS_TYPE && (!PX4LITE_RPI_GNSS_RAW_STATS_ENABLE || !PX4LITE_ENABLE_RPI_GNSS_RAW_UPLINK)){return 0U;}
    if(type==PX4LITE_GNSS_RAW_UPLINK_FRAME_TYPE && !PX4LITE_ENABLE_RPI_GNSS_RAW_UPLINK){return 0U;}
    if(type>=PX4LITE_BMI088_UPLINK_RAW_TYPE && type<=PX4LITE_BMI088_UPLINK_STATUS_TYPE && !PX4LITE_ENABLE_RPI_BMI088_UPLINK){return 0U;}
  }
#if !PX4LITE_RPI_GNSS_PARSED_TX_ENABLE
  if(msg->msgid==MAVLINK_MSG_ID_GPS_RAW_INT || msg->msgid==MAVLINK_MSG_ID_GLOBAL_POSITION_INT || msg->msgid==MAVLINK_MSG_ID_OPEN_DRONE_ID_LOCATION || msg->msgid==MAVLINK_MSG_ID_OPEN_DRONE_ID_SYSTEM){return 0U;}
  if(msg->msgid==MAVLINK_MSG_ID_NAMED_VALUE_INT){
    char name[10];uint8_t length=(msg->len>8U)?(uint8_t)(msg->len-8U):0U;
    if(length>sizeof(name)){length=sizeof(name);}memset(name,0,sizeof(name));if(length){memcpy(name,&payload[8],length);}
    if(memcmp(name,"GNSS_SAT",8U)==0 || memcmp(name,"GNSSUTC",7U)==0 || memcmp(name,"BAROALT",7U)==0){return 0U;}
  }
#endif
  return 1U;
}
/**
 * @brief RPi(USART6)发送趟的周期，对每项取 1Hz 下限。
 * @details
 * RPi 遥测复用 LoRa 编码器与同一批周期宏，直接改宏会连累 LoRa 空口。这里对 USART6 单独
 * 施加 PX4LITE_MAVLINK_RPI_TELEM_MIN_PERIOD_MS 下限，把整条上行统一压到不快于 1Hz，
 * 而 LoRa 侧调度仍用 MavTx_ItemPeriodMs 的原周期。
 */
static uint32_t MavTx_RpiItemPeriodMs(const MavTx_Item_t *item, uint32_t now_ms)
{
  uint32_t period = MavTx_ItemPeriodMs(item, now_ms);
  return (period < PX4LITE_MAVLINK_RPI_TELEM_MIN_PERIOD_MS) ? PX4LITE_MAVLINK_RPI_TELEM_MIN_PERIOD_MS : period;
}

/**
 * @brief 依据当前 magic/len/seq/sysid/compid/msgid 与载荷重算 MAVLink CRC。
 * @details
 * 改写 compid 或 seq 后 s_message.checksum 失配，接收端会判为 CRC 错误。
 * 本函数按 MAVLink1/2 头部布局重算校验和并写回 s_message.checksum，
 * 供 RPi 镜像帧与 RPi 专属扩展帧复用。
 */
static void MavTx_RecomputeChecksum(mavlink_message_t *msg)
{
  uint8_t header[MAVLINK_CORE_HEADER_LEN + 1U];
  uint8_t header_len;
  uint16_t checksum;

  if (msg->magic == MAVLINK_STX_MAVLINK1) {
    header_len = MAVLINK_CORE_HEADER_MAVLINK1_LEN;
    header[0] = msg->magic;
    header[1] = msg->len;
    header[2] = msg->seq;
    header[3] = msg->sysid;
    header[4] = msg->compid;
    header[5] = (uint8_t)(msg->msgid & 0xFFU);
  } else {
    header_len = MAVLINK_CORE_HEADER_LEN;
    header[0] = msg->magic;
    header[1] = msg->len;
    header[2] = msg->incompat_flags;
    header[3] = msg->compat_flags;
    header[4] = msg->seq;
    header[5] = msg->sysid;
    header[6] = msg->compid;
    header[7] = (uint8_t)(msg->msgid & 0xFFU);
    header[8] = (uint8_t)((msg->msgid >> 8) & 0xFFU);
    header[9] = (uint8_t)((msg->msgid >> 16) & 0xFFU);
  }

  /* CRC 覆盖全部 header_len 个核心头字节 header[1..header_len](不含 STX)：
     v2 为 len..msgid[2] 共 9 字节，v1 为 len..msgid 共 5 字节。此前误用 header_len-1U，
     漏掉最后一个字节(v2 的 msgid 高字节、v1 的 msgid)，导致每一帧 CRC 都算错——
     树莓派/pymavlink 按官方公式核验时全部 BAD_DATA(见排查报告 2026-07-08)。 */
  checksum = crc_calculate(&header[1], (uint16_t)header_len);
  crc_accumulate_buffer(&checksum, _MAV_PAYLOAD(msg), msg->len);
  crc_accumulate(mavlink_get_crc_extra(msg), &checksum);
  msg->checksum = checksum;
}
#endif

#if PX4LITE_ENABLE_RPI_MAVLINK
/**
 * @brief 经Pi出口政策筛选后镜像MAVLink帧到USART6，屏蔽解析GPS值但保留身份帧。
 * @details
 * 临时改写 compid=193 和 RPi 独立序号后只写 USART6，
 * 返回前恢复调用方原帧。RPi 链路自成连续序列(镜像帧、
 * RPi 专属帧、RemoteID 身份镜像共用 s_rpi_tx_seq)，让树莓派侧丢包统计正确；LoRa/RemoteID
 * 各自的 COMM_0 通道序号不受影响。屏蔽项返回IDLE，不改调用方继续发往UART4的原帧。
 */
Px4Lite_Result_t Px4Lite_MavlinkTxMirrorToRpi(mavlink_message_t *msg)
{
  uint8_t original_component_id;
  uint8_t original_seq;
  uint16_t original_checksum;
  uint16_t length;

  if (msg == 0) { return PX4LITE_INVALID_PARAM; }
  if (!MavTx_RpiMessageAllowed(msg)) { return PX4LITE_IDLE; }

  original_component_id = msg->compid;
  original_seq = msg->seq;
  original_checksum = msg->checksum;

  msg->compid = PX4LITE_RPI_MAVLINK_COMPONENT_ID;
  msg->seq    = s_rpi_tx_seq++;
  MavTx_RecomputeChecksum(msg);

  length = mavlink_msg_to_send_buffer(s_frame, msg);

  msg->compid   = original_component_id;
  msg->seq      = original_seq;
  msg->checksum = original_checksum;

  if ((length == 0U) || (length > (uint16_t)sizeof(s_frame))) { return PX4LITE_IO_ERROR; }
  return Px4Lite_RpiMavlinkSend(s_frame, length);
}
#endif

#if PX4LITE_ENABLE_RPI_MAVLINK
/**
 * @brief 将已编码(compid=193, COMM_0)的 s_message 仅发送到树莓派 USART6。
 * @details
 * 调用方用 encode_chan 在 COMM_0 上编码 RPi 专属扩展消息，这会占用一个 LoRa
 * 发送序号，但该帧不经 LoRa。这里先把 COMM_0 序号回退，避免远端 LoRa 接收方
 * 把这个"空洞"误判为丢包(见 Px4Lite_MavlinkTxRun 内相关注释)，再用 RPi 独立
 * 序号重新编号并重算 CRC，最后只写 USART6。
 */
static Px4Lite_Result_t MavTx_SendRpiExclusive(void)
{
  mavlink_status_t *chan;
  uint16_t length;

  chan = mavlink_get_channel_status(MAVLINK_COMM_0);
  if (chan != 0) { chan->current_tx_seq = s_message.seq; }
  if (!MavTx_RpiMessageAllowed(&s_message)) { return PX4LITE_IDLE; }

  /* RPi frames reuse encoders on COMM_0, then restore COMM_0 and retag with
     the lightweight RPi sequence so LoRa sequence numbers stay continuous. */
  s_message.compid = PX4LITE_RPI_MAVLINK_COMPONENT_ID;
  s_message.seq    = s_rpi_tx_seq++;
  MavTx_RecomputeChecksum(&s_message);

  length = mavlink_msg_to_send_buffer(s_frame, &s_message);
  if ((length == 0U) || (length > (uint16_t)sizeof(s_frame))) { return PX4LITE_IO_ERROR; }
  return Px4Lite_RpiMavlinkSend(s_frame, length);
}

/** @brief 显式兼容配置才套封一个typed冻结包；默认Pi政策禁止解析测量出口。 */
static Px4Lite_Result_t MavTx_SendRpiGnssUplink(uint32_t now_ms)
{
#if PX4LITE_RPI_GNSS_PARSED_TX_ENABLE && PX4LITE_ENABLE_RPI_GNSS_UPLINK
  Px4Lite_GnssUplinkView_t view;
  mavlink_tunnel_t packet;
  Px4Lite_Result_t result;
  if (!Px4Lite_ModuleExperimentEnabled(PX4LITE_MODULE_GNSS)) { return PX4LITE_IDLE; }
  result=Px4Lite_GnssUplinkPeek(now_ms,&view);
  if(result!=PX4LITE_OK) { return result; }
  if(view.payload==0 || view.length>PX4LITE_GNSS_UPLINK_PAYLOAD_MAX || view.length==0U) {
    Px4Lite_GnssUplinkResult(PX4LITE_INVALID_PARAM,now_ms);return PX4LITE_INVALID_PARAM;
  }
  memset(&packet,0,sizeof(packet));packet.payload_type=view.payload_type;
  packet.target_system=0U;packet.target_component=0U;packet.payload_length=view.length;
  memcpy(packet.payload,view.payload,view.length);
  (void)mavlink_msg_tunnel_encode_chan(Px4Lite_IdentityGetMavlinkSystemId(),PX4LITE_RPI_MAVLINK_COMPONENT_ID,MavTx_Channel(),&s_message,&packet);
  result=MavTx_SendRpiExclusive();
  Px4Lite_GnssUplinkResult(result,Px4Lite_PlatformGetMs());
  return result;
#else
  (void)now_ms;return PX4LITE_IDLE;
#endif
}

/** @brief 独立RAW通道一次只发送一个分片或统计，不读取typed或屏幕捕获缓存。 */
static Px4Lite_Result_t MavTx_SendRpiGnssRawUplink(uint32_t now_ms)
{
#if PX4LITE_ENABLE_RPI_GNSS_RAW_UPLINK
  Px4Lite_GnssRawUplinkView_t view;
  mavlink_tunnel_t packet;
  Px4Lite_Result_t result;
  if (!Px4Lite_ModuleExperimentEnabled(PX4LITE_MODULE_GNSS)) { return PX4LITE_IDLE; }
  result=Px4Lite_GnssRawUplinkPeek(now_ms,&view);
  if(result!=PX4LITE_OK){return result;}
  if(view.payload==0 || !view.length || view.length>PX4LITE_GNSS_RAW_UPLINK_PAYLOAD_MAX){Px4Lite_GnssRawUplinkResult(PX4LITE_INVALID_PARAM,now_ms);return PX4LITE_INVALID_PARAM;}
  memset(&packet,0,sizeof(packet));packet.payload_type=view.payload_type;packet.payload_length=view.length;
  memcpy(packet.payload,view.payload,view.length);
  (void)mavlink_msg_tunnel_encode_chan(Px4Lite_IdentityGetMavlinkSystemId(),PX4LITE_RPI_MAVLINK_COMPONENT_ID,MavTx_Channel(),&s_message,&packet);
  result=MavTx_SendRpiExclusive();Px4Lite_GnssRawUplinkResult(result,Px4Lite_PlatformGetMs());return result;
#else
  (void)now_ms;return PX4LITE_IDLE;
#endif
}

#if PX4LITE_ENABLE_RPI_BMI088_UPLINK
/** @brief BMI第五路一次只封装一个64B包，不走普通遥测1Hz门限或LoRa出口。 */
static Px4Lite_Result_t MavTx_SendRpiBmi088Uplink(uint32_t now_ms)
{
  Px4Lite_Bmi088UplinkView_t view;
  mavlink_tunnel_t packet;
  Px4Lite_Result_t result;
  if (!Px4Lite_ModuleExperimentEnabled(PX4LITE_MODULE_IMU)) { return PX4LITE_IDLE; }
  result=Px4Lite_Bmi088UplinkPeek(now_ms,&view);
  if(result!=PX4LITE_OK) { return result; }
  if(view.payload==0 || view.length!=PX4LITE_BMI088_UPLINK_PAYLOAD_SIZE) {
    Px4Lite_Bmi088UplinkResult(PX4LITE_INVALID_PARAM,now_ms);return PX4LITE_INVALID_PARAM;
  }
  memset(&packet,0,sizeof(packet));packet.payload_type=view.payload_type;packet.payload_length=view.length;
  memcpy(packet.payload,view.payload,view.length);
  (void)mavlink_msg_tunnel_encode_chan(Px4Lite_IdentityGetMavlinkSystemId(),PX4LITE_RPI_MAVLINK_COMPONENT_ID,MavTx_Channel(),&s_message,&packet);
  result=MavTx_SendRpiExclusive();Px4Lite_Bmi088UplinkResult(result,Px4Lite_PlatformGetMs());return result;
}
#endif

/** @brief 在旧速率上发送切换接受帧；仅发送完整后才重新配置 UART6。 */
static Px4Lite_Result_t MavTx_SendRpiBaudSwitchResponse(void)
{
  Px4Lite_RpiBaudSwitchResponseView_t response;
  mavlink_tunnel_t packet;
  Px4Lite_Result_t result;

  result = Px4Lite_RpiBaudSwitchPeekResponse(&response);
  if (result != PX4LITE_OK) { return result; }
  if ((response.payload == 0) || (response.payload_length != PX4LITE_RPI_BAUD_PAYLOAD_LENGTH) ||
      (response.payload_length > (uint8_t)sizeof(packet.payload))) {
    Px4Lite_RpiBaudSwitchResponseFailed(PX4LITE_INVALID_PARAM);
    return PX4LITE_INVALID_PARAM;
  }

  memset(&packet, 0, sizeof(packet));
  packet.target_system = response.target_system;
  packet.target_component = response.target_component;
  packet.payload_type = response.payload_type;
  packet.payload_length = response.payload_length;
  memcpy(packet.payload, response.payload, response.payload_length);
  (void)mavlink_msg_tunnel_encode_chan(Px4Lite_IdentityGetMavlinkSystemId(),
                                        PX4LITE_RPI_MAVLINK_COMPONENT_ID,
                                        MavTx_Channel(), &s_message, &packet);
  result = MavTx_SendRpiExclusive();
  if (result == PX4LITE_OK) {
    /* BSP_RpiUART_Send 使用 HAL_UART_Transmit，成功返回表示最后一位已从 UART 移出。 */
    (void)Px4Lite_RpiBaudSwitchResponseSent();
  } else {
    /* 只记录本次未执行提示，保留既有重试；BUSY由接收事务观察器忽略。 */
    Px4Lite_RpiBaudSwitchResponseFailed(result);
  }
  return result;
}

/** @brief 最高优先级发送 H1 受控回显响应。 */
static Px4Lite_Result_t MavTx_SendRpiH1EchoResponse(void)
{
  Px4Lite_RpiH1EchoResponseView_t response;
  mavlink_tunnel_t packet;
  Px4Lite_Result_t result;

  result = Px4Lite_RpiH1EchoPeekResponse(&response);
  if (result != PX4LITE_OK) { return result; }
  if ((response.payload == 0) || (response.payload_length > (uint8_t)sizeof(packet.payload))) {
    return PX4LITE_INVALID_PARAM;
  }

  memset(&packet, 0, sizeof(packet));
  packet.target_system = response.target_system;
  packet.target_component = response.target_component;
  packet.payload_type = response.payload_type;
  packet.payload_length = response.payload_length;
  if (response.payload_length > 0U) {
    memcpy(packet.payload, response.payload, response.payload_length);
  }
  (void)mavlink_msg_tunnel_encode_chan(Px4Lite_IdentityGetMavlinkSystemId(),
                                        PX4LITE_RPI_MAVLINK_COMPONENT_ID,
                                        MavTx_Channel(), &s_message, &packet);
  result = MavTx_SendRpiExclusive();
  if (result == PX4LITE_OK) { Px4Lite_RpiH1EchoResponseSent(); }
  return result;
}
#endif

/**
 * @brief 把命令来源链路映射到待发 ACK 槽位。
 */
static uint8_t MavTx_LinkToAckSlot(Px4Lite_MavlinkLink_t link)
{
  return (link == PX4LITE_MAVLINK_LINK_RPI) ? MAV_TX_ACK_SLOT_RPI : MAV_TX_ACK_SLOT_LORA;
}

static void MavTx_QueueAck(uint16_t command, uint8_t result, uint8_t target_system, uint8_t target_component, Px4Lite_MavlinkLink_t link)
{
  MavTx_PendingAck_t *slot = &s_pending_ack[MavTx_LinkToAckSlot(link)];

  slot->valid            = 1U;
  slot->command          = command;
  slot->result           = result;
  slot->target_system    = target_system;
  slot->target_component = target_component;
}




/**
 * @brief 判断当前是否处于双方互相查看的半双工高负载状态。
 */
/**
 * @brief 将有符号 Framework 数值饱和收窄到 MAVLink int16 字段。
 */
static int16_t MavTx_SaturateInt16(int32_t value)
{
  if (value > INT16_MAX) { return INT16_MAX; }
  if (value < INT16_MIN) { return INT16_MIN; }
  return (int16_t)value;
}

#if PX4LITE_ENABLE_BATTERY
/**
 * @brief 将无符号 Framework 数值饱和收窄到 MAVLink uint16 字段。
 */
static uint16_t MavTx_SaturateUint16(uint32_t value)
{
  return (value > UINT16_MAX) ? UINT16_MAX : (uint16_t)value;
}
#endif

static int32_t MavTx_SaturateInt32FromU32(uint32_t value)
{
  return (value > (uint32_t)INT32_MAX) ? INT32_MAX : (int32_t)value;
}

static uint32_t MavTx_DateYmdToYyMmDd(uint32_t date_ymd)
{
  uint32_t year;
  uint32_t month;
  uint32_t day;

  year  = date_ymd / 10000UL;
  month = (date_ymd / 100UL) % 100UL;
  day   = date_ymd % 100UL;
  if ((year < 2000UL) || (year > 2099UL) || (month < 1UL) || (month > 12UL) || (day < 1UL) || (day > 31UL)) { return 0U; }
  return ((year % 100UL) * 10000UL) + (month * 100UL) + day;
}

static uint32_t MavTx_TimeHhMmSsToSeconds(uint32_t time_hhmmss)
{
  uint32_t hours;
  uint32_t minutes;
  uint32_t seconds;

  hours   = time_hhmmss / 10000UL;
  minutes = (time_hhmmss / 100UL) % 100UL;
  seconds = time_hhmmss % 100UL;
  if ((hours > 23UL) || (minutes > 59UL) || (seconds > 59UL)) { return 86400UL; }
  return (hours * 3600UL) + (minutes * 60UL) + seconds;
}

static uint8_t MavTx_SaturatePercent(uint8_t value)
{
  return (value > 100U) ? 100U : value;
}

#if PX4LITE_ENABLE_BATTERY
static uint32_t MavTx_AbsI32(int32_t value)
{
  return (value < 0) ? (uint32_t)(-value) : (uint32_t)value;
}

/**
 * @brief 将 mA 电流转换为 MAVLink BATTERY_STATUS 使用的 10mA 单位。
 *
 * @param[in] current_ma 电流，单位 mA；显示链路只关心幅值。
 *
 * @return MAVLink current_battery 字段值，单位 10mA。
 */
static int16_t MavTx_SaturateCentiAmp(int32_t current_ma)
{
  uint32_t centi_amp;

  centi_amp = MavTx_AbsI32(current_ma) / 10U;
  if (centi_amp > (uint32_t)INT16_MAX) { return INT16_MAX; }
  return (int16_t)centi_amp;
}
#endif

/**
 * @brief 将摄氏度浮点温度转换为 MAVLink 使用的摄氏度 * 100。
 *
 * @param[in] temperature_c 温度，单位摄氏度。
 *
 * @return 饱和后的摄氏度 * 100 定点值。
 */
static int16_t MavTx_SaturateCdegFromFloat(float temperature_c)
{
  float cdeg = temperature_c * 100.0f;

  if (cdeg > (float)INT16_MAX) { return INT16_MAX; }
  if (cdeg < (float)INT16_MIN) { return INT16_MIN; }
  return (int16_t)((cdeg >= 0.0f) ? (cdeg + 0.5f) : (cdeg - 0.5f));
}

/**
 * @brief 将 degree*100 航向角归一化到 [0, 35999]。
 */
static uint16_t MavTx_NormalizeHeading(int32_t heading_deg100)
{
  int32_t normalized = heading_deg100 % 36000;

  if (normalized < 0) { normalized += 36000; }
  return (uint16_t)normalized;
}

/**
 * @brief 将 degree*100 角度转换为弧度。
 *
 * @param[in] value 角度，单位 degree * 100。
 *
 * @return 角度弧度值。
 */
static float MavTx_Deg100ToRad(int32_t value)
{
  return ((float)value) * MAV_TX_DEG100_TO_RAD;
}

/**
 * @brief 将 NMEA GGA fix quality 映射为 MAVLink GPS_FIX_TYPE。
 */
static uint8_t MavTx_MapGpsFixType(uint8_t fix_quality)
{
  switch (fix_quality) {
    case 0U:
      return (uint8_t)GPS_FIX_TYPE_NO_FIX;
    case 2U:
      return (uint8_t)GPS_FIX_TYPE_DGPS;
    case 4U:
      return (uint8_t)GPS_FIX_TYPE_RTK_FIXED;
    case 5U:
      return (uint8_t)GPS_FIX_TYPE_RTK_FLOAT;
    case 1U:
    case 6U:
    default:
      return (uint8_t)GPS_FIX_TYPE_3D_FIX;
  }
}

/**
 * @brief 返回 GPS 和北斗可见卫星数量之和。
 */
static uint8_t MavTx_VisibleSatellites(const Px4Lite_SensorGnss_t *gnss)
{
  uint16_t total = (uint16_t)gnss->gps_visible + (uint16_t)gnss->bds_visible;

  return (total > UINT8_MAX) ? UINT8_MAX : (uint8_t)total;
}

/**
 * @brief 序列化当前 MAVLink 消息并仅提交给 LoRa。
 */
static Px4Lite_Result_t MavTx_SendToLora(void)
{
  uint16_t length;

  length = mavlink_msg_to_send_buffer(s_frame, &s_message);
  if ((length == 0U) || (length > (uint16_t)sizeof(s_frame))) { return PX4LITE_IO_ERROR; }

  if (s_tx_enabled == 0U) { return PX4LITE_OK; }
  return Px4Lite_LoRaSend(s_frame, length);
}

/**
 * @brief 按当前发送目标(s_send_target)把已编码的 s_message 提交给对应链路。
 * @details
 * LoRa 趟(MAV_TX_TARGET_LORA)只发 USART3→E22；RPi 趟(MAV_TX_TARGET_RPI)经
 * MavTx_SendRpiExclusive 只写 USART6(改 compid=193、使用轻量 RPi 独立序号)。
 * 同一批编码器被两趟复用，各趟目标不同、状态各自独立(见 s_module_state_part 等)，
 * 因此 RPi 遥测不再靠"搭 LoRa 便车的镜像"，LoRa 忙/掉线也能满调度送达 RPi。
 */
static Px4Lite_Result_t MavTx_SendPrepared(void)
{
#if PX4LITE_ENABLE_RPI_MAVLINK
  if (s_send_target == MAV_TX_TARGET_RPI) { return MavTx_SendRpiExclusive(); }
#endif
  return MavTx_SendToLora();
}

/**
 * @brief 发送指定槽位的待发 COMMAND_ACK。
 *
 * @param[in] slot 待发槽位(MAV_TX_ACK_SLOT_*)，由命令来源链路决定，需与当前发送趟一致。
 * @param[in] now_ms 当前系统毫秒时间。
 */
static Px4Lite_Result_t MavTx_SendPendingAck(uint8_t slot, uint32_t now_ms)
{
  mavlink_command_ack_t packet;
  MavTx_PendingAck_t *pending;
  Px4Lite_Result_t result;

  (void)now_ms;
  if (slot >= MAV_TX_ACK_SLOT_COUNT) { return PX4LITE_INVALID_PARAM; }
  pending = &s_pending_ack[slot];
  if (pending->valid == 0U) { return PX4LITE_IDLE; }

  memset(&packet, 0, sizeof(packet));
  packet.command          = pending->command;
  packet.result           = pending->result;
  packet.progress         = UINT8_MAX;
  packet.result_param2    = 0;
  /* target 原样回填命令来源 sysid/compid；出口由 slot 对应的发送趟决定，不由 target 反推。 */
  packet.target_system    = pending->target_system;
  packet.target_component = pending->target_component;

  (void)mavlink_msg_command_ack_encode_chan(Px4Lite_IdentityGetMavlinkSystemId(), PX4LITE_MAVLINK_COMPONENT_ID, MavTx_Channel(), &s_message, &packet);
  result = MavTx_SendPrepared();
  if (result == PX4LITE_OK) {
    pending->valid = 0U;
    s_stats.command_ack_tx_count++;
    s_stats.last_message_id = MAVLINK_MSG_ID_COMMAND_ACK;
  }
  return result;
}

#if PX4LITE_ENABLE_CNS_CONTROL && PX4LITE_ENABLE_RPI_MAVLINK
/**
 * @brief CNS应答优先于H1和周期遥测；同步UART发送成功才释放电机令牌或模块切屏声光。
 * @details 过期项仅撤出FIFO，不释放动作门禁；普通电机动作由Control独立检查2秒时限。
 *          物理链路不可用或超出有界接收容量时不伪称2秒已送达Pi。
 */
static Px4Lite_Result_t MavTx_SendCnsAck(uint32_t now_ms)
{
  mavlink_command_ack_t packet;
  MavTx_CnsAck_t *pending;
  Px4Lite_Result_t result;
  uint32_t token;
  /* 调用者时刻可能早于同轮其他阻塞I/O；为完整UART发送预留其现有超时预算。 */
  now_ms = Px4Lite_PlatformGetMs();
  while (s_cns_ack_count) {
    pending = &s_cns_ack[s_cns_ack_read];
    if ((uint32_t)(now_ms - pending->queued_ms) <
        PX4LITE_CNS_ACK_TIMEOUT_MS - PX4LITE_RPI_MAVLINK_UART_TIMEOUT_MS) { break; }
    s_cns_ack_read = (uint8_t)((s_cns_ack_read + 1U) % PX4LITE_CNS_ACK_QUEUE_DEPTH);
    --s_cns_ack_count; ++s_cns_ack_expired;
  }
  if (!s_cns_ack_count) { return PX4LITE_IDLE; }
  pending = &s_cns_ack[s_cns_ack_read];
  memset(&packet, 0, sizeof(packet));
  packet.command = pending->command;
  packet.result = pending->result;
  packet.progress = UINT8_MAX;
  packet.result_param2 = pending->reason;
  packet.target_system = pending->target_system;
  packet.target_component = 191U;
  (void)mavlink_msg_command_ack_encode_chan(Px4Lite_IdentityGetMavlinkSystemId(),
      PX4LITE_RPI_MAVLINK_COMPONENT_ID, MavTx_Channel(), &s_message, &packet);
  result = MavTx_SendRpiExclusive();
  if (result == PX4LITE_OK) {
    token = pending->token;
    s_cns_ack_read = (uint8_t)((s_cns_ack_read + 1U) % PX4LITE_CNS_ACK_QUEUE_DEPTH);
    --s_cns_ack_count;
    ++s_stats.command_ack_tx_count;
    s_stats.last_message_id = MAVLINK_MSG_ID_COMMAND_ACK;
    if (packet.command == PX4LITE_CNS_MODULE_SWITCH_COMMAND) {
      if ((packet.result == MAV_RESULT_ACCEPTED) &&
          ((uint32_t)(Px4Lite_PlatformGetMs() - pending->queued_ms) < PX4LITE_CNS_ACK_TIMEOUT_MS)) {
        Px4Lite_ModuleExperimentAck((Px4Lite_ModuleId_t)(token >> 1U), (uint8_t)(token & 1U));
      }
    } else if (token) { Px4Lite_ControlCnsAckSent(token); }
  }
  return result;
}
#endif



/**
 * @brief 编码并发送 MAVLink HEARTBEAT。
 */
static Px4Lite_Result_t MavTx_SendHeartbeat(uint32_t now_ms)
{
  uint8_t base_mode = 0U;
#if PX4LITE_ENABLE_CNS_CONTROL
  if (Px4Lite_ControlCnsArmed()) { base_mode |= MAV_MODE_FLAG_SAFETY_ARMED; }
#endif
  (void)now_ms;
  (void)mavlink_msg_heartbeat_pack_chan(Px4Lite_IdentityGetMavlinkSystemId(), PX4LITE_MAVLINK_COMPONENT_ID, MavTx_Channel(), &s_message, MAV_TYPE_ONBOARD_CONTROLLER, MAV_AUTOPILOT_INVALID, base_mode, 0U, MAV_STATE_ACTIVE);

  return MavTx_SendPrepared();
}

/**
 * @brief 将最新 GNSS 快照编码为 MAVLink GPS_RAW_INT。
 */
static Px4Lite_Result_t MavTx_SendGpsRaw(uint32_t now_ms)
{
  Px4Lite_SensorGnss_t gnss;
  mavlink_gps_raw_int_t packet;
  Px4Lite_Result_t result;
  uint8_t mav_fix;

  if(s_send_target==MAV_TX_TARGET_LORA && s_lab_group_active) { gnss=s_lab_gnss; result=PX4LITE_OK; } else { result = Px4Lite_CopyGnss(&gnss); }
  if (result != PX4LITE_OK) { return PX4LITE_NOT_READY; }
  /* 首次定位前抑制 GPS_RAW，避免持续发送 no-fix 位置帧。 */
  if (gnss.fix_type == 0U) { return PX4LITE_NOT_READY; }
  if ((gnss.valid_mask & PX4LITE_GNSS_VALID_POSITION) == 0U) { return PX4LITE_NOT_READY; }
  if (Px4Lite_ElapsedMs(now_ms, gnss.position_update_ms) > PX4LITE_GNSS_MAX_AGE_MS) { return PX4LITE_STALE; }
  if (Px4Lite_IsFresh(&gnss.header, now_ms, PX4LITE_GNSS_MAX_AGE_MS) == 0U) { return PX4LITE_STALE; }
  if (s_send_target==MAV_TX_TARGET_RPI && (gnss.header.sequence == s_last_gps_sequence[s_send_target])) { return PX4LITE_IDLE; }

  memset(&packet, 0, sizeof(packet));

  /* GNSS topic 不提供完整 UTC epoch，这里按 MAVLink 允许的系统启动后时间填充。 */
  packet.time_usec = (uint64_t)gnss.position_update_ms * 1000ULL;

  mav_fix                   = MavTx_MapGpsFixType(gnss.fix_type);
  /* 高度已失效时只声明二维定位，不能以新的 GGA/RMC 刷新旧高度。 */
  if (((gnss.valid_mask & PX4LITE_GNSS_VALID_ALTITUDE) == 0U) ||
      (Px4Lite_ElapsedMs(now_ms, gnss.altitude_update_ms) > PX4LITE_GNSS_MAX_AGE_MS)) { mav_fix = (uint8_t)GPS_FIX_TYPE_2D_FIX; }
  packet.fix_type           = mav_fix;
  packet.eph                = (gnss.hdop_x100 != 0U) ? gnss.hdop_x100 : UINT16_MAX;
  packet.epv                = UINT16_MAX;
  packet.satellites_visible = MavTx_VisibleSatellites(&gnss);

  if (mav_fix >= (uint8_t)GPS_FIX_TYPE_2D_FIX) {
    packet.lat = gnss.latitude_e7;
    packet.lon = gnss.longitude_e7;
    packet.alt = (mav_fix >= (uint8_t)GPS_FIX_TYPE_3D_FIX) ? gnss.altitude_mm : 0;
    packet.vel = UINT16_MAX;
    packet.cog = UINT16_MAX;
    if (((gnss.valid_mask & PX4LITE_GNSS_VALID_VELOCITY) != 0U) &&
        (Px4Lite_ElapsedMs(now_ms, gnss.velocity_update_ms) <= PX4LITE_GNSS_MAX_AGE_MS)) {
      packet.vel = (gnss.ground_speed_cms < UINT16_MAX) ? (uint16_t)gnss.ground_speed_cms : (UINT16_MAX - 1U);
      packet.cog = MavTx_NormalizeHeading(gnss.heading_deg100);
    }
  } else {
    packet.vel = UINT16_MAX;
    packet.cog = UINT16_MAX;
  }

  /* ATGM336H 当前未提供这些精度和双天线字段。 */
  packet.alt_ellipsoid = 0;
  packet.h_acc         = UINT32_MAX;
  packet.v_acc         = UINT32_MAX;
  packet.vel_acc       = UINT32_MAX;
  packet.hdg_acc       = UINT32_MAX;
  packet.yaw           = 0U;

  (void)mavlink_msg_gps_raw_int_encode_chan(Px4Lite_IdentityGetMavlinkSystemId(), PX4LITE_MAVLINK_COMPONENT_ID, MavTx_Channel(), &s_message, &packet);

  result = MavTx_SendPrepared();
  if (result == PX4LITE_OK) { s_last_gps_sequence[s_send_target] = gnss.header.sequence; }
  return result;
}

/**
 * @brief 用标准 NAMED_VALUE_INT 发送 GPS/北斗可见与使用卫星数。
 *
 * @details
 * name 固定为 "GNSS_SAT"。uint32 布局：0..7 位为 GPS visible，8..15 位为北斗
 * visible，16..23 位为 GPS used，24..31 位为北斗 used。
 */
static Px4Lite_Result_t MavTx_SendGnssDetail(uint32_t now_ms)
{
  Px4Lite_SensorGnss_t gnss;
  mavlink_named_value_int_t packet;
  Px4Lite_Result_t result;
  uint32_t packed;

  result = Px4Lite_CopyGnss(&gnss);
  if (result != PX4LITE_OK) { return PX4LITE_NOT_READY; }
  /* 卫星细节跟随 GPS_RAW 策略：定位成功后才发送。 */
  if (gnss.fix_type == 0U) { return PX4LITE_NOT_READY; }
  if ((gnss.valid_mask & PX4LITE_GNSS_VALID_POSITION) == 0U) { return PX4LITE_NOT_READY; }
  if (Px4Lite_ElapsedMs(now_ms, gnss.position_update_ms) > PX4LITE_GNSS_MAX_AGE_MS) { return PX4LITE_STALE; }
  if (Px4Lite_IsFresh(&gnss.header, now_ms, PX4LITE_GNSS_MAX_AGE_MS) == 0U) { return PX4LITE_STALE; }
  if (gnss.header.sequence == s_last_detail_sequence[s_send_target]) { return PX4LITE_IDLE; }

  packed = (uint32_t)gnss.gps_visible | ((uint32_t)gnss.bds_visible << 8U) | ((uint32_t)gnss.gps_used << 16U) | ((uint32_t)gnss.bds_used << 24U);

  memset(&packet, 0, sizeof(packet));
  packet.time_boot_ms = now_ms;
  packet.value        = (int32_t)packed;
  memcpy(packet.name, "GNSS_SAT", 8U);

  (void)mavlink_msg_named_value_int_encode_chan(Px4Lite_IdentityGetMavlinkSystemId(), PX4LITE_MAVLINK_COMPONENT_ID, MavTx_Channel(), &s_message, &packet);

  result = MavTx_SendPrepared();
  if (result == PX4LITE_OK) { s_last_detail_sequence[s_send_target] = gnss.header.sequence; }
  return result;
}

/**
 * @brief 将最新估计器姿态编码为 MAVLink ATTITUDE。
 */
static Px4Lite_Result_t MavTx_SendAttitude(uint32_t now_ms)
{
  Px4Lite_VehicleNavigation_t navigation;
  mavlink_attitude_t packet;
  Px4Lite_Result_t result;

  if(s_send_target==MAV_TX_TARGET_LORA && s_lab_group_active) { navigation=s_lab_navigation; result=PX4LITE_OK; } else { result = Px4Lite_CopyNavigation(&navigation); }
  if (result != PX4LITE_OK) { return PX4LITE_NOT_READY; }
  if (Px4Lite_IsFresh(&navigation.header, now_ms, PX4LITE_IMU_MAX_AGE_MS) == 0U) { return PX4LITE_STALE; }
  if ((navigation.valid_mask & PX4LITE_NAV_VALID_ATTITUDE) == 0U) { return PX4LITE_NOT_READY; }
  if (s_send_target==MAV_TX_TARGET_RPI && (navigation.header.sequence == s_last_attitude_sequence[s_send_target])) { return PX4LITE_IDLE; }

  memset(&packet, 0, sizeof(packet));
  packet.time_boot_ms = now_ms;
  packet.roll         = MavTx_Deg100ToRad(navigation.roll_deg100);
  packet.pitch        = MavTx_Deg100ToRad(navigation.pitch_deg100);
  packet.yaw          = MavTx_Deg100ToRad(navigation.yaw_deg100);
  packet.rollspeed    = MavTx_Deg100ToRad(navigation.roll_rate_dps100);
  packet.pitchspeed   = MavTx_Deg100ToRad(navigation.pitch_rate_dps100);
  packet.yawspeed     = MavTx_Deg100ToRad(navigation.yaw_rate_dps100);

  (void)mavlink_msg_attitude_encode_chan(Px4Lite_IdentityGetMavlinkSystemId(), PX4LITE_MAVLINK_COMPONENT_ID, MavTx_Channel(), &s_message, &packet);

  result = MavTx_SendPrepared();
  if (result == PX4LITE_OK) { s_last_attitude_sequence[s_send_target] = navigation.header.sequence; }
  return result;
}

/**
 * @brief 将导航快照编码为 MAVLink GLOBAL_POSITION_INT。
 */
static Px4Lite_Result_t MavTx_SendPosition(uint32_t now_ms)
{
  Px4Lite_VehicleNavigation_t navigation;
  mavlink_global_position_int_t packet;

  if (Px4Lite_CopyNavigation(&navigation) != PX4LITE_OK) { return PX4LITE_NOT_READY; }
  if (Px4Lite_IsFresh(&navigation.header, now_ms, PX4LITE_GNSS_MAX_AGE_MS) == 0U) { return PX4LITE_STALE; }
  /* GLOBAL_POSITION_INT 没有速度未知值；仅字段齐全时发送，位置单域由 GPS_RAW_INT 承载。 */
  if ((navigation.valid_mask & (PX4LITE_NAV_VALID_POSITION | PX4LITE_NAV_VALID_VELOCITY | PX4LITE_NAV_VALID_ALTITUDE)) !=
      (PX4LITE_NAV_VALID_POSITION | PX4LITE_NAV_VALID_VELOCITY | PX4LITE_NAV_VALID_ALTITUDE)) { return PX4LITE_NOT_READY; }

  memset(&packet, 0, sizeof(packet));
  packet.time_boot_ms = now_ms;
  packet.lat          = navigation.latitude_e7;
  packet.lon          = navigation.longitude_e7;
  packet.alt          = navigation.fused_altitude_mm;

  /* 后续 Home 模块应提供相对高度。 */
  packet.relative_alt = 0;

  if ((navigation.valid_mask & PX4LITE_NAV_VALID_VELOCITY) != 0U) {
    packet.vx = MavTx_SaturateInt16(navigation.velocity_north_cms);
    packet.vy = MavTx_SaturateInt16(navigation.velocity_east_cms);
    packet.vz = MavTx_SaturateInt16(navigation.velocity_down_cms);
  }

  packet.hdg = ((navigation.valid_mask & PX4LITE_NAV_VALID_ATTITUDE) != 0U) ? MavTx_NormalizeHeading(navigation.yaw_deg100) : UINT16_MAX;

  (void)mavlink_msg_global_position_int_encode_chan(Px4Lite_IdentityGetMavlinkSystemId(), PX4LITE_MAVLINK_COMPONENT_ID, MavTx_Channel(), &s_message, &packet);

  return MavTx_SendPrepared();
}

/**
 * @brief 使用标准 NAMED_VALUE_INT 独立发送融合高度，不依赖 GPS 定位有效。
 * @details
 * 融合高度(气压计+GPS对齐校正)有独立的 PX4LITE_NAV_VALID_ALTITUDE 有效位，
 * GPS 未定位时 GLOBAL_POSITION_INT 整帧被抑制，这里单独广播高度，让地面站
 * 在没有 GPS 定位的情况下也能看到气压高度。
 */
static Px4Lite_Result_t MavTx_SendBaroAltitude(uint32_t now_ms)
{
  Px4Lite_VehicleNavigation_t navigation;
  mavlink_named_value_int_t packet;

  if (Px4Lite_CopyNavigation(&navigation) != PX4LITE_OK) { return PX4LITE_NOT_READY; }
  if (Px4Lite_IsFresh(&navigation.header, now_ms, PX4LITE_BARO_MAX_AGE_MS) == 0U) { return PX4LITE_STALE; }
  if ((navigation.valid_mask & PX4LITE_NAV_VALID_ALTITUDE) == 0U) { return PX4LITE_NOT_READY; }

  memset(&packet, 0, sizeof(packet));
  packet.time_boot_ms = now_ms;
  packet.value         = navigation.fused_altitude_mm;
  memcpy(packet.name, "BAROALT", 7U);

  (void)mavlink_msg_named_value_int_encode_chan(Px4Lite_IdentityGetMavlinkSystemId(), PX4LITE_MAVLINK_COMPONENT_ID, MavTx_Channel(), &s_message, &packet);

  return MavTx_SendPrepared();
}

/**
 * @brief 将启用的第一组输入编码为 BATTERY_STATUS id=0；禁用时不复制或发送。
 */
static Px4Lite_Result_t MavTx_SendBatteryStatus(uint32_t now_ms)
{
#if PX4LITE_ENABLE_BATTERY1
  Px4Lite_BatteryStatus_t battery;
  mavlink_battery_status_t packet;
  Px4Lite_Result_t result;
  uint8_t i;

  if(s_send_target==MAV_TX_TARGET_LORA && s_lab_group_active) { battery=s_lab_battery[0]; result=PX4LITE_OK; } else { result = Px4Lite_CopyBattery(&battery); }
  if (result != PX4LITE_OK) { return PX4LITE_NOT_READY; }
  if (Px4Lite_IsFresh(&battery.header, now_ms, PX4LITE_BATTERY_MAX_AGE_MS) == 0U) { return PX4LITE_STALE; }
  if (s_send_target==MAV_TX_TARGET_RPI && (battery.header.sequence == s_last_battery_sequence[s_send_target])) { return PX4LITE_IDLE; }

  memset(&packet, 0, sizeof(packet));
  packet.id               = 0U;
  packet.battery_function = (uint8_t)MAV_BATTERY_FUNCTION_ALL;
  packet.type             = (uint8_t)MAV_BATTERY_TYPE_UNKNOWN;
  packet.temperature      = INT16_MAX;
  for (i = 0U; i < 10U; ++i) { packet.voltages[i] = UINT16_MAX; }
  packet.voltages[0]       = MavTx_SaturateUint16(battery.voltage_mv);
  packet.current_battery   = (battery.current_valid != 0U) ? MavTx_SaturateCentiAmp(battery.current_ma) : -1;
  packet.current_consumed  = -1;
  packet.energy_consumed   = -1;
  packet.battery_remaining = (int8_t)battery.percent;
  packet.time_remaining    = 0;
  packet.charge_state      = (battery.low_voltage != 0U) ? (uint8_t)MAV_BATTERY_CHARGE_STATE_LOW : (uint8_t)MAV_BATTERY_CHARGE_STATE_OK;

  (void)mavlink_msg_battery_status_encode_chan(Px4Lite_IdentityGetMavlinkSystemId(), PX4LITE_MAVLINK_COMPONENT_ID, MavTx_Channel(), &s_message, &packet);

  result = MavTx_SendPrepared();
  if (result == PX4LITE_OK) { s_last_battery_sequence[s_send_target] = battery.header.sequence; }
  return result;
#else
  (void)now_ms;
  return PX4LITE_NOT_READY;
#endif
}

/* 电池1电流(BAT1CUR)已由 BATTERY_STATUS.current_battery 覆盖，删去冗余的自定义帧。 */

/**
 * @brief 将启用的第二组输入编码为 BATTERY_STATUS id=1，保持既有协议身份。
 * @note 第一组禁用时不把第二组改成 id=0；消费者必须按 ID 解释测量来源。
 * @note 本组作为通用供电输入，只发送测得的电压和电流；不从电压推断 SOC 或充电状态。
 */
static Px4Lite_Result_t MavTx_SendBattery2(uint32_t now_ms)
{
#if PX4LITE_ENABLE_BATTERY2
  Px4Lite_BatteryStatus_t battery;
  mavlink_battery_status_t packet;
  Px4Lite_Result_t result;
  uint8_t i;

  if(s_send_target==MAV_TX_TARGET_LORA && s_lab_group_active) { battery=s_lab_battery[1]; } else if (Px4Lite_CopyBattery2(&battery) != PX4LITE_OK) { return PX4LITE_NOT_READY; }
  if (Px4Lite_IsFresh(&battery.header, now_ms, PX4LITE_BATTERY_MAX_AGE_MS) == 0U) { return PX4LITE_STALE; }
  if (s_send_target==MAV_TX_TARGET_RPI && (battery.header.sequence == s_last_battery2_sequence[s_send_target])) { return PX4LITE_IDLE; }

  memset(&packet, 0, sizeof(packet));
  packet.id               = 1U; /* 电池2 */
  packet.battery_function = (uint8_t)MAV_BATTERY_FUNCTION_ALL;
  packet.type             = (uint8_t)MAV_BATTERY_TYPE_UNKNOWN;
  packet.temperature      = INT16_MAX;
  for (i = 0U; i < 10U; ++i) { packet.voltages[i] = UINT16_MAX; }
  packet.voltages[0]       = MavTx_SaturateUint16(battery.voltage_mv);
  packet.current_battery   = (battery.current_valid != 0U) ? MavTx_SaturateCentiAmp(battery.current_ma) : -1;
  packet.current_consumed  = -1;
  packet.energy_consumed   = -1;
  packet.battery_remaining = -1;
  packet.time_remaining    = 0;
  packet.charge_state      = (uint8_t)MAV_BATTERY_CHARGE_STATE_UNDEFINED;

  (void)mavlink_msg_battery_status_encode_chan(Px4Lite_IdentityGetMavlinkSystemId(), PX4LITE_MAVLINK_COMPONENT_ID, MavTx_Channel(), &s_message, &packet);
  result = MavTx_SendPrepared();
  if (result == PX4LITE_OK) { s_last_battery2_sequence[s_send_target] = battery.header.sequence; }
  return result;
#else
  (void)now_ms;
  return PX4LITE_NOT_READY;
#endif
}

/**
 * @brief 将统一 UTC 日期时间编码为 GNSSUTC 扩展帧。
 * @details
 * 优先使用时间服务快照：GNSS 有定位时由 GNSS 校准，GNSS 未定位或不可用时由 RTC 兜底。
 * 保持原 `GNSSUTC` name 和 yymmdd + 当日秒格式，避免破坏 RPi 既有解析。
 */
static Px4Lite_Result_t MavTx_SendDateTime(uint32_t now_ms)
{
  Px4Lite_TimeSnapshot_t time;
  mavlink_named_value_int_t packet;
  uint32_t utc_date;
  uint32_t utc_sec;

  if (Px4Lite_CopyTime(&time) != PX4LITE_OK) { return PX4LITE_NOT_READY; }
  if (Px4Lite_IsFresh(&time.header, now_ms, PX4LITE_TIME_STALE_MS) == 0U) { return PX4LITE_STALE; }
  utc_date = MavTx_DateYmdToYyMmDd(time.utc_date_ymd);
  utc_sec  = MavTx_TimeHhMmSsToSeconds(time.utc_time_hhmmss);
  if ((utc_date == 0U) || (utc_sec >= 86400UL)) { return PX4LITE_NOT_READY; }

  memset(&packet, 0, sizeof(packet));
  packet.time_boot_ms = utc_sec;
  packet.value        = (int32_t)utc_date;
  memcpy(packet.name, "GNSSUTC", 7U);

  (void)mavlink_msg_named_value_int_encode_chan(Px4Lite_IdentityGetMavlinkSystemId(), PX4LITE_MAVLINK_COMPONENT_ID, MavTx_Channel(), &s_message, &packet);
  return MavTx_SendPrepared();
}

/**
 * @brief 将最新气压计 topic 编码为官方 MAVLink SCALED_PRESSURE(msgID 29)。
 * @details
 * 一帧同时带 press_abs(hPa)+temperature(cdegC)，比拆成两个自定义 NAMED_VALUE 更标准更完整。
 * press_diff 无来源置 0。不去重、每周期发(fresh 检查即可)。
 */
static Px4Lite_Result_t MavTx_SendScaledPressure(uint32_t now_ms)
{
  Px4Lite_SensorBaro_t baro;
  mavlink_scaled_pressure_t packet;

  if(s_send_target==MAV_TX_TARGET_LORA && s_lab_group_active) { baro=s_lab_baro; } else if (Px4Lite_CopyBaro(&baro) != PX4LITE_OK) { return PX4LITE_NOT_READY; }
  if (Px4Lite_IsFresh(&baro.header, now_ms, PX4LITE_BARO_MAX_AGE_MS) == 0U) { return PX4LITE_STALE; }

  memset(&packet, 0, sizeof(packet));
  packet.time_boot_ms           = baro.header.sample_time_ms;
  packet.press_abs              = baro.pressure_pa / 100.0f;
  packet.press_diff             = 0.0f;
  packet.temperature            = MavTx_SaturateCdegFromFloat(baro.temperature_c);
  packet.temperature_press_diff = 0;

  (void)mavlink_msg_scaled_pressure_encode_chan(Px4Lite_IdentityGetMavlinkSystemId(), PX4LITE_MAVLINK_COMPONENT_ID, MavTx_Channel(), &s_message, &packet);
  return MavTx_SendPrepared();
}

/**
 * @brief 判断模块状态是否可映射为 MAVLink healthy。
 */
static uint8_t MavTx_ModuleHealthy(Px4Lite_State_t state)
{
  return ((state == PX4LITE_STATE_ONLINE) || (state == PX4LITE_STATE_DEGRADED)) ? 1U : 0U;
}

static Px4Lite_Result_t MavTx_SendEnvHumidity(uint32_t now_ms)
{
  Px4Lite_SensorBaro_t baro;
  mavlink_named_value_int_t packet;
  Px4Lite_Result_t result;
  int32_t humidity_x10;

  if(s_send_target==MAV_TX_TARGET_LORA && s_lab_group_active) { baro=s_lab_baro; result=PX4LITE_OK; } else { result = Px4Lite_CopyBaro(&baro); }
  if (result != PX4LITE_OK) { return PX4LITE_NOT_READY; }
  if (Px4Lite_IsFresh(&baro.header, now_ms, PX4LITE_BARO_MAX_AGE_MS) == 0U) { return PX4LITE_STALE; }

  humidity_x10 = (int32_t)((baro.relative_humidity_pct * 10.0f) + 0.5f);
  if (humidity_x10 < 0) { humidity_x10 = 0; }
  if (humidity_x10 > 1000) { humidity_x10 = 1000; }

  memset(&packet, 0, sizeof(packet));
  packet.time_boot_ms = baro.header.sample_time_ms;
  packet.value = humidity_x10;
  (void)memcpy(packet.name, "HUMIDITY", 8U);

  (void)mavlink_msg_named_value_int_encode_chan(Px4Lite_IdentityGetMavlinkSystemId(), PX4LITE_MAVLINK_COMPONENT_ID, MavTx_Channel(), &s_message, &packet);
  return MavTx_SendPrepared();
}

/**
 * @brief 将 Framework 告警严重度映射为 MAVLink 严重度。
 *
 * @param[in] severity Framework 告警严重度。
 *
 * @return MAVLink MAV_SEVERITY 枚举值。
 */


/**
 * @brief 将模块编号映射为 STATUSTEXT 中的短名称。
 *
 * @param[in] module_id Framework 模块编号。
 *
 * @return 常量字符串短名称。
 */


/**
 * @brief 将低 4 bit 数值转换为大写十六进制字符。
 *
 * @param[in] value 待转换数值。
 *
 * @return 十六进制字符。
 */


/**
 * @brief 构造 MAVLink STATUSTEXT 文本字段。
 *
 * @param[out] text MAVLink 文本缓冲区，固定 50 字节。
 * @param[in] prefix 文本前缀。
 * @param[in] module 模块短名称。
 * @param[in] fault_code Framework 故障码。
 */


/**
 * @brief 将当前最高活动告警编码为 MAVLink STATUSTEXT。
 */


/**
 * @brief 将 Framework 传感器在位、服务启停和健康状态编码为 SYS_STATUS。
 */
static Px4Lite_Result_t MavTx_SendSystemStatus(uint32_t now_ms)
{
  Px4Lite_SystemHealth_t health;
  mavlink_sys_status_t packet;
#if PX4LITE_ENABLE_BATTERY1
  Px4Lite_BatteryStatus_t battery;
#endif
  uint32_t present = 0U;
  uint32_t enabled = 0U;
  uint32_t healthy = 0U;

  if (Px4Lite_CopyHealth(&health) != PX4LITE_OK) { return PX4LITE_NOT_READY; }
  if (Px4Lite_IsFresh(&health.header, now_ms, PX4LITE_HEALTH_PERIOD_MS * 5U) == 0U) { return PX4LITE_STALE; }

#if PX4LITE_ENABLE_GNSS
  present |= MAV_SYS_STATUS_SENSOR_GPS;
  if (Px4Lite_ModuleExperimentEnabled(PX4LITE_MODULE_GNSS) != 0U) {
    enabled |= MAV_SYS_STATUS_SENSOR_GPS;
    if (MavTx_ModuleHealthy(health.module_state[PX4LITE_MODULE_GNSS]) != 0U) { healthy |= MAV_SYS_STATUS_SENSOR_GPS; }
  }
#endif

#if PX4LITE_ENABLE_IMU
  present |= MAV_SYS_STATUS_SENSOR_3D_GYRO | MAV_SYS_STATUS_SENSOR_3D_ACCEL;
  if (Px4Lite_ModuleExperimentEnabled(PX4LITE_MODULE_IMU) != 0U) {
    enabled |= MAV_SYS_STATUS_SENSOR_3D_GYRO | MAV_SYS_STATUS_SENSOR_3D_ACCEL;
    if (MavTx_ModuleHealthy(health.module_state[PX4LITE_MODULE_IMU]) != 0U) {
      healthy |= MAV_SYS_STATUS_SENSOR_3D_GYRO | MAV_SYS_STATUS_SENSOR_3D_ACCEL;
    }
  }
#endif

#if PX4LITE_ENABLE_BARO
  present |= MAV_SYS_STATUS_SENSOR_ABSOLUTE_PRESSURE;
  if (Px4Lite_ModuleExperimentEnabled(PX4LITE_MODULE_BARO) != 0U) {
    enabled |= MAV_SYS_STATUS_SENSOR_ABSOLUTE_PRESSURE;
    if (MavTx_ModuleHealthy(health.module_state[PX4LITE_MODULE_BARO]) != 0U) { healthy |= MAV_SYS_STATUS_SENSOR_ABSOLUTE_PRESSURE; }
  }
#endif

  memset(&packet, 0, sizeof(packet));
  packet.onboard_control_sensors_present = present;
  packet.onboard_control_sensors_enabled = enabled;
  packet.onboard_control_sensors_health  = healthy;
  packet.voltage_battery                 = UINT16_MAX;
  packet.current_battery                 = -1;
  packet.battery_remaining               = -1;
#if PX4LITE_ENABLE_BATTERY1
  if ((Px4Lite_CopyBattery(&battery) == PX4LITE_OK) && (Px4Lite_IsFresh(&battery.header, now_ms, PX4LITE_BATTERY_MAX_AGE_MS) != 0U)) {
    packet.voltage_battery   = MavTx_SaturateUint16(battery.voltage_mv);
    packet.current_battery   = (battery.current_valid != 0U) ? MavTx_SaturateCentiAmp(battery.current_ma) : -1;
    packet.battery_remaining = (int8_t)battery.percent;
  }
#endif

  (void)mavlink_msg_sys_status_encode_chan(Px4Lite_IdentityGetMavlinkSystemId(), PX4LITE_MAVLINK_COMPONENT_ID, MavTx_Channel(), &s_message, &packet);

  return MavTx_SendPrepared();
}

/**
 * @brief 使用标准 NAMED_VALUE_INT 发送 Framework 模块状态分片。
 * @details
 * MODSTAT0/MODSTAT1 每帧打包 8 个模块状态，每个状态占 4 bit，模块顺序与
 * Px4Lite_ModuleId_t 一致。该帧用于让对端和地面站看到与本机界面同源的模块状态。
 */
static Px4Lite_Result_t MavTx_SendModuleState(uint32_t now_ms)
{
  Px4Lite_SystemHealth_t health;
  mavlink_named_value_int_t packet;
  uint32_t packed = 0U;
  uint8_t part;
  uint8_t i;
  uint8_t module_index;
  Px4Lite_Result_t result;

  if (Px4Lite_CopyHealth(&health) != PX4LITE_OK) { return PX4LITE_NOT_READY; }
  if (Px4Lite_IsFresh(&health.header, now_ms, PX4LITE_HEALTH_PERIOD_MS * 5U) == 0U) { return PX4LITE_STALE; }

  part = (uint8_t)(s_module_state_part[s_send_target] % 2U);
  for (i = 0U; i < 8U; i++) {
    module_index = (uint8_t)((part * 8U) + i);
    if (module_index < (uint8_t)PX4LITE_MODULE_COUNT) {
      packed |= (((uint32_t)health.module_state[module_index] & 0x0FUL) << (i * 4U));
    }
  }

  memset(&packet, 0, sizeof(packet));
  packet.time_boot_ms = now_ms;
  packet.value        = (int32_t)packed;
  if (part == 0U) {
    memcpy(packet.name, "MODSTAT0", 8U);
  } else {
    memcpy(packet.name, "MODSTAT1", 8U);
  }

  (void)mavlink_msg_named_value_int_encode_chan(Px4Lite_IdentityGetMavlinkSystemId(), PX4LITE_MAVLINK_COMPONENT_ID, MavTx_Channel(), &s_message, &packet);

  result = MavTx_SendPrepared();
  if (result == PX4LITE_OK) { s_module_state_part[s_send_target] = (uint8_t)((s_module_state_part[s_send_target] + 1U) % 2U); }
  return result;
}







static Px4Lite_Result_t MavTx_SendMotorPair(uint32_t now_ms, uint8_t pair_part, const Px4Lite_MotorOutputs_t *motor_in)
{
  Px4Lite_MotorOutputs_t motor;
  mavlink_named_value_int_t packet;
  uint32_t packed;
  Px4Lite_Result_t result;
  uint8_t first;
  uint8_t duty0;
  uint8_t duty1;

  if (motor_in == 0) {
    result = Px4Lite_CopyMotor(&motor);
    if (result != PX4LITE_OK) { return PX4LITE_NOT_READY; }
  } else {
    motor = *motor_in;
  }
  if (Px4Lite_IsFresh(&motor.header, now_ms, PX4LITE_CONTROL_FAILSAFE_TIMEOUT_MS * 5U) == 0U) { return PX4LITE_STALE; }


  pair_part = (uint8_t)(pair_part % MAV_TX_MOTOR_PAIR_COUNT);
  first = (uint8_t)(pair_part * 2U);
  duty0 = (first < PX4LITE_MOTOR_COUNT) ? MavTx_SaturatePercent(motor.duty_percent[first]) : 0U;
  duty1 = ((uint8_t)(first + 1U) < PX4LITE_MOTOR_COUNT) ? MavTx_SaturatePercent(motor.duty_percent[(uint8_t)(first + 1U)]) : 0U;
  packed = ((uint32_t)duty0) |
           (((uint32_t)duty1) << 8U) |
           (((uint32_t)motor.run_state & 0x01UL) << 16U) |
           (((uint32_t)MavTx_SaturatePercent(motor.speed_level)) << 24U);

  memset(&packet, 0, sizeof(packet));
  packet.time_boot_ms = motor.header.sample_time_ms;
  packet.value        = (int32_t)packed;
  if (pair_part == 0U) {
    memcpy(packet.name, "MOTOR12", 7U);
  } else {
    memcpy(packet.name, "MOTOR34", 7U);
  }

  (void)mavlink_msg_named_value_int_encode_chan(Px4Lite_IdentityGetMavlinkSystemId(), PX4LITE_MAVLINK_COMPONENT_ID, MavTx_Channel(), &s_message, &packet);
  return MavTx_SendPrepared();
}

static Px4Lite_Result_t MavTx_SendMotorStatus(uint32_t now_ms)
{
  Px4Lite_Result_t result;

  result = MavTx_SendMotorPair(now_ms, s_motor_pair_part[s_send_target], 0);
  if (result == PX4LITE_OK) { s_motor_pair_part[s_send_target] = (uint8_t)((s_motor_pair_part[s_send_target] + 1U) % MAV_TX_MOTOR_PAIR_COUNT); }
  return result;
}

/**
 * @brief 使用标准 SERVO_OUTPUT_RAW 发送四路实际 PWM 高电平脉宽。
 *
 * @details
 * MOTOR12/MOTOR34 继续承载百分比、运行状态和兼容速度等级；本消息只补充 Control
 * 使用同一线性关系写入 BSP 的精确脉宽，不把显示层的文本换算结果当作遥测事实。
 */
static Px4Lite_Result_t MavTx_SendMotorPulseStatus(uint32_t now_ms)
{
  Px4Lite_MotorOutputs_t motor;
  mavlink_servo_output_raw_t packet;

  if (Px4Lite_CopyMotor(&motor) != PX4LITE_OK) { return PX4LITE_NOT_READY; }
  if (Px4Lite_IsFresh(&motor.header, now_ms, PX4LITE_CONTROL_FAILSAFE_TIMEOUT_MS * 5U) == 0U) { return PX4LITE_STALE; }

  memset(&packet, 0, sizeof(packet));
  packet.time_usec  = motor.header.sample_time_ms * 1000U;
  packet.port       = 0U;
  packet.servo1_raw = motor.pulse_us[0];
  packet.servo2_raw = motor.pulse_us[1];
  packet.servo3_raw = motor.pulse_us[2];
  packet.servo4_raw = motor.pulse_us[3];
  (void)mavlink_msg_servo_output_raw_encode_chan(Px4Lite_IdentityGetMavlinkSystemId(), PX4LITE_MAVLINK_COMPONENT_ID, MavTx_Channel(), &s_message, &packet);
  return MavTx_SendPrepared();
}






static void MavTx_RecordResult(Px4Lite_Result_t result, uint32_t now_ms, uint32_t period_ms, uint32_t *next_ms, uint32_t message_id, uint32_t *success_count)
{
  if (result == PX4LITE_OK) {
    *next_ms                = now_ms + period_ms;
    *success_count          = *success_count + 1U;
    s_stats.last_message_id = message_id;
  } else {
    *next_ms = now_ms + PX4LITE_MAVLINK_RETRY_PERIOD_MS;

    if ((result == PX4LITE_NOT_READY) || (result == PX4LITE_IDLE)) {
      s_stats.no_data_count++;
    } else if (result == PX4LITE_STALE) {
      s_stats.stale_count++;
    } else if (result == PX4LITE_BUSY) {
      s_stats.busy_count++;
    } else {
      s_stats.error_count++;
    }
  }
}

/* 小端写 16 位，TUNNEL payload 多字节字段统一小端(LoRa 全量告警表与 RPi 侧共用)。 */
static void MavTx_TunPutU16(uint8_t *p, uint16_t v)
{
  p[0] = (uint8_t)(v & 0xFFU);
  p[1] = (uint8_t)((v >> 8) & 0xFFU);
}

/**
 * @brief 打包完整告警表为 TUNNEL payload(payload_type=0x8001)。
 * @details
 * 表头 2 字节：ver + active_count；每行 7 字节：source_id(1)+fault_code(2,LE)+
 * severity(1)+active(1)+age_s(2,LE)。只收 active 行，最多 PX4LITE_MODULE_COUNT 行。
 * 布局与 RPi 侧 DecodeAlarmTable 逐字段一致。返回 payload 长度(至少 2 字节表头)。
 */
static uint16_t MavTx_PackAlarmTable(uint8_t ver, uint32_t now_ms, uint8_t *out, uint16_t out_cap)
{
  uint16_t off = 2U;
  uint8_t n = 0U;
  uint16_t i;
  Px4Lite_AlarmRecord_t rec;

  if ((out == 0) || (out_cap < 2U)) { return 0U; }

  for (i = 0U; i < (uint16_t)PX4LITE_MODULE_COUNT; ++i) {
    uint8_t *row;
    uint32_t age_s;

    if (Px4Lite_CopyAlarmRecord(i, &rec) != PX4LITE_OK) { continue; }
    if (rec.active == 0U) { continue; }
    if ((uint16_t)(off + 7U) > out_cap) { break; }

    row    = &out[off];
    row[0] = (uint8_t)(rec.source_id & 0xFFU);
    MavTx_TunPutU16(&row[1], rec.fault_code);
    row[3] = (uint8_t)rec.severity;
    row[4] = rec.active;
    age_s  = (now_ms - rec.raised_ms) / 1000U;
    if (age_s > 0xFFFFU) { age_s = 0xFFFFU; }
    MavTx_TunPutU16(&row[5], (uint16_t)age_s);

    off = (uint16_t)(off + 7U);
    n++;
  }

  out[0] = ver;
  out[1] = n;
  return off;
}

#if PX4LITE_ENABLE_RPI_MAVLINK
/**
 * @brief 打包当前完整消息日志为 TUNNEL payload(payload_type=0x8002)。
 * @details
 * 表头 3 字节：latest_seq(2,LE)+count；每条 8 字节：sequence(2,LE)+message_id(2,LE)+
 * time(3 字节，按 RPi 契约填时/分/秒各 1 字节)+severity(1)。取当前日志全量快照
 * (最近最多 9 条)，RPi 侧按 sequence 去重。返回 payload 长度。
 * 注意 time 用时/分/秒三字节，非旧 tunnel 的 U24 十进制，遵循 RPi 数据格式文档。
 */
static uint16_t MavTx_PackMessageLogTable(uint8_t *out, uint16_t out_cap)
{
  /* 全量日志暂存(~144B)用 static 而非栈局部：本函数只由 CommTask 单线程调用，
     避免与调用方 MavTx_SendRpiMessageLogTable 的 mavlink_tunnel_t packet(133B)
     同时占栈约 277B(CommTask 栈仅 1536B)。static 不可重入，但此处无重入。 */
  static Px4Lite_LogEntry_t entries[9U];
  uint16_t latest_seq = 0U;
  uint16_t count;
  uint16_t off = 3U;
  uint8_t n = 0U;
  uint16_t i;

  if ((out == 0) || (out_cap < 3U)) { return 0U; }

  count = Px4Lite_LocalMsgLogCopy(entries, 9U, 0, &latest_seq);
  for (i = 0U; i < count; ++i) {
    uint8_t *row;
    uint32_t t;

    if ((uint16_t)(off + 8U) > out_cap) { break; }
    row = &out[off];
    MavTx_TunPutU16(&row[0], entries[i].sequence);
    MavTx_TunPutU16(&row[2], entries[i].message_id);
    t = entries[i].time_hhmmss;
    row[4] = (uint8_t)((t / 10000U) % 100U); /* 时 */
    row[5] = (uint8_t)((t / 100U) % 100U);   /* 分 */
    row[6] = (uint8_t)(t % 100U);            /* 秒 */
    row[7] = (uint8_t)entries[i].severity;

    off = (uint16_t)(off + 8U);
    n++;
  }

  MavTx_TunPutU16(&out[0], latest_seq);
  out[2] = n;
  return off;
}

/**
 * @brief RPi 专属：用 NAMED_VALUE_INT("LORASTAT") 报告 LoRa 链路状态。
 * @details
 * 树莓派不接 LoRa 串口，需由本机把 LoRa 链路状态转达。value 位布局：
 *   [0:15]  接收侧估算丢包率，单位 0.1%(0..1000)
 *   [16:23] LoRa 节点 ID
 *   [24]    LoRa 模块在位标志
 *   [25:27] LoRa 链路状态枚举(Px4Lite_State_t)，主动关闭时为 DISABLED
 * 仅发 USART6，不进入 LoRa 目录。
 */
static Px4Lite_Result_t MavTx_SendRpiLoraStatus(uint32_t now_ms)
{
  Px4Lite_CommDebugInfo_t info;
  mavlink_named_value_int_t packet;
  uint32_t packed;
  uint16_t loss;
  uint8_t state;

  Px4Lite_LoRaGetDebugInfo(&info);
  loss  = (info.rx_loss_rate_x10 > 1000U) ? 1000U : info.rx_loss_rate_x10;
  state = (uint8_t)((Px4Lite_ModuleExperimentEnabled(PX4LITE_MODULE_LORA) != 0U) ?
                    Px4Lite_LoRaGetState(now_ms) : PX4LITE_STATE_DISABLED);

  packed  = (uint32_t)loss & 0xFFFFUL;
  packed |= ((uint32_t)Px4Lite_IdentityGetNodeId() & 0xFFUL) << 16U;
  packed |= ((uint32_t)((Px4Lite_LoRaIsPresent() != 0U) ? 1U : 0U)) << 24U;
  packed |= ((uint32_t)(state & 0x07U)) << 25U;

  memset(&packet, 0, sizeof(packet));
  packet.time_boot_ms = now_ms;
  packet.value        = (int32_t)packed;
  memcpy(packet.name, "LORASTAT", 8U);

  (void)mavlink_msg_named_value_int_encode_chan(Px4Lite_IdentityGetMavlinkSystemId(), PX4LITE_RPI_MAVLINK_COMPONENT_ID, MavTx_Channel(), &s_message, &packet);
  return MavTx_SendRpiExclusive();
}

/**
 * @brief RPi 专属：用 NAMED_VALUE_INT("LORATX") 报告 LoRa 发送完成帧计数。
 * @details value 为 `tx_frame_count`，time_boot_ms 为本机 LoRa 最近一次发送完成时间，单位 ms。
 * 仅发 USART6，不改变既有 LORASTAT 位布局。
 */
static Px4Lite_Result_t MavTx_SendRpiLoraTxCount(uint32_t now_ms)
{
  Px4Lite_CommDebugInfo_t info;
  mavlink_named_value_int_t packet;

  Px4Lite_LoRaGetDebugInfo(&info);

  memset(&packet, 0, sizeof(packet));
  packet.time_boot_ms = info.last_tx_ms;
  packet.value        = MavTx_SaturateInt32FromU32(info.tx_frame_count);
  memcpy(packet.name, "LORATX", 6U);

  (void)now_ms;
  (void)mavlink_msg_named_value_int_encode_chan(Px4Lite_IdentityGetMavlinkSystemId(), PX4LITE_RPI_MAVLINK_COMPONENT_ID, MavTx_Channel(), &s_message, &packet);
  return MavTx_SendRpiExclusive();
}

/**
 * @brief RPi 专属：用 NAMED_VALUE_INT("LORARX") 报告 LoRa 接收完整帧计数。
 * @details value 为 `rx_frame_count`，time_boot_ms 为本机最近收到合法 MAVLink 帧时间，单位 ms。
 * 仅发 USART6，不改变既有 LORASTAT 位布局。
 */
static Px4Lite_Result_t MavTx_SendRpiLoraRxCount(uint32_t now_ms)
{
  Px4Lite_CommDebugInfo_t info;
  mavlink_named_value_int_t packet;

  Px4Lite_LoRaGetDebugInfo(&info);

  memset(&packet, 0, sizeof(packet));
  packet.time_boot_ms = info.last_rx_ms;
  packet.value        = MavTx_SaturateInt32FromU32(info.rx_frame_count);
  memcpy(packet.name, "LORARX", 6U);

  (void)now_ms;
  (void)mavlink_msg_named_value_int_encode_chan(Px4Lite_IdentityGetMavlinkSystemId(), PX4LITE_RPI_MAVLINK_COMPONENT_ID, MavTx_Channel(), &s_message, &packet);
  return MavTx_SendRpiExclusive();
}

/**
 * @brief RPi 专属：用 NAMED_VALUE_INT("RIDSTAT") 报告 RemoteID 广播状态。
 * @details
 * value 位布局：[0:15] 位置广播成功计数低 16 位；[16:31] 编码/提交错误计数低 16 位。
 * time_boot_ms 复用 RemoteID 最近一次成功提交时间，树莓派据此判断广播是否仍在推进。
 * 仅发 USART6。
 */
static Px4Lite_Result_t MavTx_SendRpiRemoteIdStatus(uint32_t now_ms)
{
  Px4Lite_RemoteIdTxStats_t rid;
  mavlink_named_value_int_t packet;
  uint32_t packed;

  Px4Lite_RemoteIdTxGetStats(&rid);
  packed  = (uint32_t)(rid.location_count & 0xFFFFUL);
  packed |= ((uint32_t)(rid.error_count & 0xFFFFUL)) << 16U;

  memset(&packet, 0, sizeof(packet));
  packet.time_boot_ms = rid.last_success_ms;
  packet.value        = (int32_t)packed;
  memcpy(packet.name, "RIDSTAT", 7U);

  (void)now_ms;
  (void)mavlink_msg_named_value_int_encode_chan(Px4Lite_IdentityGetMavlinkSystemId(), PX4LITE_RPI_MAVLINK_COMPONENT_ID, MavTx_Channel(), &s_message, &packet);
  return MavTx_SendRpiExclusive();
}

/**
 * @brief RPi 专属：用 TUNNEL(payload_type=0x8001) 发送完整活动告警表。
 * @details
 * 替代 LoRa 上的 ALRMHI/ALRMMSK 摘要，给树莓派逐行完整告警表(D1=全量)。无活动告警
 * 时 count=0，让 RPi 侧感知告警已清空。仅发 USART6。
 */
static Px4Lite_Result_t MavTx_SendRpiAlarmTable(uint32_t now_ms)
{
  mavlink_tunnel_t packet;
  uint16_t len;

  memset(&packet, 0, sizeof(packet));
  len = MavTx_PackAlarmTable(1U, now_ms, packet.payload, (uint16_t)sizeof(packet.payload));
  if (len < 2U) { return PX4LITE_NOT_READY; }

  packet.target_system    = 0U;
  packet.target_component = 0U;
  packet.payload_type     = 0x8001U;
  packet.payload_length   = (uint8_t)len;

  (void)mavlink_msg_tunnel_encode_chan(Px4Lite_IdentityGetMavlinkSystemId(), PX4LITE_RPI_MAVLINK_COMPONENT_ID, MavTx_Channel(), &s_message, &packet);
  return MavTx_SendRpiExclusive();
}

/**
 * @brief RPi 专属：用 TUNNEL(payload_type=0x8002) 发送完整消息日志快照。
 * @details
 * 替代 LoRa 上的单条 LOGSYNC，一帧带当前全部日志(最近最多 9 条)，
 * RPi 侧按 sequence 去重。周期性重发即为全量重播。仅发 USART6。
 */
static Px4Lite_Result_t MavTx_SendRpiMessageLogTable(uint32_t now_ms)
{
  mavlink_tunnel_t packet;
  uint16_t len;

  (void)now_ms;
  memset(&packet, 0, sizeof(packet));
  len = MavTx_PackMessageLogTable(packet.payload, (uint16_t)sizeof(packet.payload));
  if (len < 3U) { return PX4LITE_NOT_READY; }

  packet.target_system    = 0U;
  packet.target_component = 0U;
  packet.payload_type     = 0x8002U;
  packet.payload_length   = (uint8_t)len;

  (void)mavlink_msg_tunnel_encode_chan(Px4Lite_IdentityGetMavlinkSystemId(), PX4LITE_RPI_MAVLINK_COMPONENT_ID, MavTx_Channel(), &s_message, &packet);
  return MavTx_SendRpiExclusive();
}
#endif

#if PX4LITE_ENABLE_RPI_MAVLINK
/*
 * 树莓派专属出口目录。这些帧只写 USART6(compid 193)、不进入 LoRa 空口，构成 RPi 的
 * "全量数据出口"。它们经 Px4Lite_MavlinkTxRunRpi 独立调度——不受 LoRa 服务状态、
 * LoRa 半双工占空、s_tx_enabled(远端查看)约束，LoRa 忙/掉线时 RPi 仍持续收数据。
 */
static const MavTx_Item_t s_mav_tx_rpi_catalog[] = {
    {"RPILORA", 1U, PX4LITE_MAVLINK_RPI_LORASTAT_PERIOD_MS, MAVLINK_MSG_ID_NAMED_VALUE_INT, &s_next_rpi_lorastat_ms, &s_rpi_lorastat_count, MavTx_SendRpiLoraStatus, 0, MAV_TX_SCOPE_ALWAYS},
    {"RPILORATX", 1U, PX4LITE_MAVLINK_RPI_LORASTAT_PERIOD_MS, MAVLINK_MSG_ID_NAMED_VALUE_INT, &s_next_rpi_loratx_ms, &s_rpi_loratx_count, MavTx_SendRpiLoraTxCount, 0, MAV_TX_SCOPE_ALWAYS},
    {"RPILORARX", 1U, PX4LITE_MAVLINK_RPI_LORASTAT_PERIOD_MS, MAVLINK_MSG_ID_NAMED_VALUE_INT, &s_next_rpi_lorarx_ms, &s_rpi_lorarx_count, MavTx_SendRpiLoraRxCount, 0, MAV_TX_SCOPE_ALWAYS},
    {"RPIRID", 1U, PX4LITE_MAVLINK_RPI_RIDSTAT_PERIOD_MS, MAVLINK_MSG_ID_NAMED_VALUE_INT, &s_next_rpi_ridstat_ms, &s_rpi_ridstat_count, MavTx_SendRpiRemoteIdStatus, 0, MAV_TX_SCOPE_ALWAYS},
    {"RPIALRM", 1U, PX4LITE_MAVLINK_RPI_ALARM_PERIOD_MS, MAVLINK_MSG_ID_TUNNEL, &s_next_rpi_alarm_ms, &s_rpi_alarm_count, MavTx_SendRpiAlarmTable, 0, MAV_TX_SCOPE_ALWAYS},
    {"RPILOG", 1U, PX4LITE_MAVLINK_RPI_LOG_PERIOD_MS, MAVLINK_MSG_ID_TUNNEL, &s_next_rpi_log_ms, &s_rpi_log_count, MavTx_SendRpiMessageLogTable, 0, MAV_TX_SCOPE_ALWAYS},
};

#define MAV_TX_RPI_CATALOG_COUNT ((uint8_t)(sizeof(s_mav_tx_rpi_catalog) / sizeof(s_mav_tx_rpi_catalog[0])))

/*
 * 树莓派独立遥测目录：直接复用 LoRa 那批编码器，但以 target=RPI 走 USART6(compid 193)，
 * 用自己的 next_ms/游标独立调度，不受 LoRa 服务状态/半双工占空约束——LoRa 忙或 E22
 * 掉线时RPi仍有独立调度。GPS解析值/UTC/融合高度受Pi专属政策，默认只通过RAW传GPS。
 * 姿态/电源/电机/系统健康等原非GPS项不受该政策影响。
 * scope 一律 ALWAYS：RPi 出口不受 LoRa 的 NAMED_VALUE 扩展开关约束。
 * 告警/日志不在此列——RPi 从 RPIALRM/RPILOG(TUNNEL 全量表)取用，避免同一数据两种格式。
 * next_ms/success_count 指针置 0：本目录改用并行数组 s_rpi_telem_next_ms/success 计时计数。
 */
static const MavTx_Item_t s_mav_tx_rpi_telem_catalog[] = {
    {"HEARTBEAT", PX4LITE_MAVLINK_ENABLE_HEARTBEAT, PX4LITE_MAVLINK_HEARTBEAT_PERIOD_MS, MAVLINK_MSG_ID_HEARTBEAT, 0, 0, MavTx_SendHeartbeat, 0, MAV_TX_SCOPE_ALWAYS},
    {"GPS_RAW", (PX4LITE_RPI_GNSS_PARSED_TX_ENABLE && PX4LITE_MAVLINK_ENABLE_GPS_RAW), PX4LITE_MAVLINK_GPS_RAW_PERIOD_MS, MAVLINK_MSG_ID_GPS_RAW_INT, 0, 0, MavTx_SendGpsRaw, 0, MAV_TX_SCOPE_ALWAYS},
    {"GNSS_DETAIL", (PX4LITE_RPI_GNSS_PARSED_TX_ENABLE && PX4LITE_MAVLINK_ENABLE_GNSS_DETAIL), PX4LITE_MAVLINK_GNSS_DETAIL_PERIOD_MS, MAVLINK_MSG_ID_NAMED_VALUE_INT, 0, 0, MavTx_SendGnssDetail, 0, MAV_TX_SCOPE_ALWAYS},
    {"ATTITUDE", PX4LITE_MAVLINK_ENABLE_ATTITUDE, PX4LITE_MAVLINK_ATTITUDE_PERIOD_MS, MAVLINK_MSG_ID_ATTITUDE, 0, 0, MavTx_SendAttitude, 0, MAV_TX_SCOPE_ALWAYS},
    {"POSITION", (PX4LITE_RPI_GNSS_PARSED_TX_ENABLE && PX4LITE_MAVLINK_ENABLE_GLOBAL_POSITION), PX4LITE_MAVLINK_POSITION_PERIOD_MS, MAVLINK_MSG_ID_GLOBAL_POSITION_INT, 0, 0, MavTx_SendPosition, 0, MAV_TX_SCOPE_ALWAYS},
    {"BAROALT", (PX4LITE_RPI_GNSS_PARSED_TX_ENABLE && PX4LITE_MAVLINK_ENABLE_GLOBAL_POSITION), PX4LITE_MAVLINK_POSITION_PERIOD_MS, MAVLINK_MSG_ID_NAMED_VALUE_INT, 0, 0, MavTx_SendBaroAltitude, 0, MAV_TX_SCOPE_ALWAYS},
    {"SYS_STATUS", PX4LITE_MAVLINK_ENABLE_SYS_STATUS, PX4LITE_MAVLINK_SYS_STATUS_PERIOD_MS, MAVLINK_MSG_ID_SYS_STATUS, 0, 0, MavTx_SendSystemStatus, 0, MAV_TX_SCOPE_ALWAYS},
    {"MODULE_STATE", PX4LITE_MAVLINK_ENABLE_MODULE_STATE, PX4LITE_MAVLINK_MODULE_STATE_PERIOD_MS, MAVLINK_MSG_ID_NAMED_VALUE_INT, 0, 0, MavTx_SendModuleState, 0, MAV_TX_SCOPE_ALWAYS},
    {"BATTERY", (PX4LITE_MAVLINK_ENABLE_BATTERY_STATUS && PX4LITE_ENABLE_BATTERY1), PX4LITE_MAVLINK_BATTERY_PERIOD_MS, MAVLINK_MSG_ID_BATTERY_STATUS, 0, 0, MavTx_SendBatteryStatus, 0, MAV_TX_SCOPE_ALWAYS},
    {"BATTERY2", (PX4LITE_MAVLINK_ENABLE_BATTERY_STATUS && PX4LITE_ENABLE_BATTERY2), PX4LITE_MAVLINK_BATTERY_PERIOD_MS, MAVLINK_MSG_ID_BATTERY_STATUS, 0, 0, MavTx_SendBattery2, 0, MAV_TX_SCOPE_ALWAYS},
    {"GNSSUTC", (PX4LITE_RPI_GNSS_PARSED_TX_ENABLE && PX4LITE_MAVLINK_ENABLE_DATETIME), PX4LITE_MAVLINK_DATETIME_PERIOD_MS, MAVLINK_MSG_ID_NAMED_VALUE_INT, 0, 0, MavTx_SendDateTime, 0, MAV_TX_SCOPE_ALWAYS},
    {"PRESSURE", PX4LITE_MAVLINK_ENABLE_SCALED_PRESSURE, PX4LITE_MAVLINK_PRESSURE_PERIOD_MS, MAVLINK_MSG_ID_SCALED_PRESSURE, 0, 0, MavTx_SendScaledPressure, 0, MAV_TX_SCOPE_ALWAYS},
    {"ENV_HUM", PX4LITE_MAVLINK_ENABLE_ENV_HUMIDITY, PX4LITE_MAVLINK_ENV_HUMIDITY_PERIOD_MS, MAVLINK_MSG_ID_NAMED_VALUE_INT, 0, 0, MavTx_SendEnvHumidity, 0, MAV_TX_SCOPE_ALWAYS},
    {"MOTOR", PX4LITE_MAVLINK_ENABLE_MOTOR_STATUS, PX4LITE_MAVLINK_MOTOR_PERIOD_MS, MAVLINK_MSG_ID_NAMED_VALUE_INT, 0, 0, MavTx_SendMotorStatus, 0, MAV_TX_SCOPE_ALWAYS},
    {"MOTOR_PULSE", PX4LITE_MAVLINK_ENABLE_MOTOR_PULSE, PX4LITE_MAVLINK_MOTOR_PULSE_PERIOD_MS, MAVLINK_MSG_ID_SERVO_OUTPUT_RAW, 0, 0, MavTx_SendMotorPulseStatus, 0, MAV_TX_SCOPE_ALWAYS},
};

#define MAV_TX_RPI_TELEM_COUNT ((uint8_t)(sizeof(s_mav_tx_rpi_telem_catalog) / sizeof(s_mav_tx_rpi_telem_catalog[0])))
static uint32_t s_rpi_telem_next_ms[MAV_TX_RPI_TELEM_COUNT];
static uint32_t s_rpi_telem_success[MAV_TX_RPI_TELEM_COUNT];
static uint8_t s_rpi_telem_index;
#endif

/** @brief BASIC_ID 广播长期 UID 身份，独立于 ESP32 在位或实验状态。 */
static Px4Lite_Result_t MavTx_SendBasicIdentity(uint32_t now_ms)
{
  mavlink_open_drone_id_basic_id_t packet;
  char product[PX4LITE_IDENTITY_VENDOR_ID_MAX_LEN];
  (void)now_ms; memset(&packet,0,sizeof(packet));
  Px4Lite_IdentityFormatVendorProductId(product,sizeof(product));
  packet.id_type=MAV_ODID_ID_TYPE_SERIAL_NUMBER; packet.ua_type=MAV_ODID_UA_TYPE_HELICOPTER_OR_MULTIROTOR;
  memcpy(packet.uas_id,product,20U);
  (void)mavlink_msg_open_drone_id_basic_id_encode_chan(Px4Lite_IdentityGetMavlinkSystemId(),PX4LITE_MAVLINK_COMPONENT_ID,MavTx_Channel(),&s_message,&packet);
  return MavTx_SendPrepared();
}
/** @brief 取消尚未提交的数据组，不撤回已由驱动复制的帧。 */
void Px4Lite_MavlinkCancelLabGroup(void) { s_lab_group_active=0U; }
/** @brief 每组只复制一次同源快照，冻结后逐帧编码，不累计历史数据。 */
static Px4Lite_Result_t MavTx_PrepareLabGroup(Px4Lite_LabData_t data,uint32_t now)
{
  uint8_t valid1,valid2;
  s_lab_group_part=0U; s_lab_group_end=1U; s_lab_group_data=data;
  switch(data) {
    case PX4LITE_LAB_GNSS:
      if(Px4Lite_CopyGnss(&s_lab_gnss)!=PX4LITE_OK || !Px4Lite_IsFresh(&s_lab_gnss.header,now,PX4LITE_GNSS_MAX_AGE_MS) || !s_lab_gnss.fix_type || !(s_lab_gnss.valid_mask&PX4LITE_GNSS_VALID_POSITION)) { return PX4LITE_NOT_READY; }
      break;
    case PX4LITE_LAB_ATTITUDE:
      if(Px4Lite_CopyNavigation(&s_lab_navigation)!=PX4LITE_OK || !Px4Lite_IsFresh(&s_lab_navigation.header,now,PX4LITE_IMU_MAX_AGE_MS) || !(s_lab_navigation.valid_mask&PX4LITE_NAV_VALID_ATTITUDE)) { return PX4LITE_NOT_READY; }
      break;
    case PX4LITE_LAB_POWER:
      /* 每组只取启用输入；禁用组不借旧缓存获得有效身份。 */
      memset(s_lab_battery, 0, sizeof(s_lab_battery));
      valid1=0U; valid2=0U;
#if PX4LITE_ENABLE_BATTERY1
      valid1=(Px4Lite_CopyBattery(&s_lab_battery[0])==PX4LITE_OK && Px4Lite_IsFresh(&s_lab_battery[0].header,now,PX4LITE_BATTERY_MAX_AGE_MS))?1U:0U;
#endif
#if PX4LITE_ENABLE_BATTERY2
      valid2=(Px4Lite_CopyBattery2(&s_lab_battery[1])==PX4LITE_OK && Px4Lite_IsFresh(&s_lab_battery[1].header,now,PX4LITE_BATTERY_MAX_AGE_MS))?1U:0U;
#endif
      if(!valid1 && !valid2) { return PX4LITE_NOT_READY; }
      s_lab_group_part=valid1?0U:1U; s_lab_group_end=valid2?2U:1U; break;
    default:
      if(Px4Lite_CopyBaro(&s_lab_baro)!=PX4LITE_OK || !Px4Lite_IsFresh(&s_lab_baro.header,now,PX4LITE_BARO_MAX_AGE_MS)) { return PX4LITE_NOT_READY; }
      s_lab_group_end=2U; break;
  }
  s_lab_group_ms=now; s_lab_group_active=1U; return PX4LITE_OK;
}

/** @brief 准入只核对当前数据，不锁存发送组；真正发送时重新复制一次。 */
Px4Lite_Result_t Px4Lite_MavlinkLabDataReady(uint8_t data,uint32_t now_ms)
{
  Px4Lite_Result_t result;
  if(data>3U) { return PX4LITE_INVALID_PARAM; }
  result=MavTx_PrepareLabGroup((Px4Lite_LabData_t)data,now_ms);
  s_lab_group_active=0U; return result;
}

Px4Lite_Result_t Px4Lite_MavlinkTxInit(uint32_t now_ms)
{
  memset(&s_message, 0, sizeof(s_message));
  memset(s_frame, 0, sizeof(s_frame));
  memset(&s_stats, 0, sizeof(s_stats));
  memset(s_last_gps_sequence, 0, sizeof(s_last_gps_sequence));
  memset(s_last_detail_sequence, 0, sizeof(s_last_detail_sequence));
  memset(s_last_attitude_sequence, 0, sizeof(s_last_attitude_sequence));
  memset(s_last_battery_sequence, 0, sizeof(s_last_battery_sequence));
  memset(s_last_battery2_sequence, 0, sizeof(s_last_battery2_sequence));
  memset(s_motor_pair_part, 0, sizeof(s_motor_pair_part));
  memset(s_module_state_part, 0, sizeof(s_module_state_part));
  s_tx_enabled = 1U;
  s_send_target = MAV_TX_TARGET_LORA;

#if PX4LITE_ENABLE_RPI_MAVLINK
  if (Px4Lite_RpiMavlinkInit() != PX4LITE_OK) { return PX4LITE_IO_ERROR; }
  if (Px4Lite_RpiH1EchoInit() != PX4LITE_OK) { return PX4LITE_IO_ERROR; }
#if PX4LITE_RPI_BAUD_SWITCH_ENABLE
  if (Px4Lite_RpiBaudSwitchInit() != PX4LITE_OK) { return PX4LITE_IO_ERROR; }
#endif
  s_rpi_tx_seq           = 0U;
  s_rpi_catalog_index    = 0U;
  s_rpi_extra_turn       = 0U;
#if PX4LITE_RPI_GNSS_PARSED_TX_ENABLE && PX4LITE_ENABLE_RPI_GNSS_UPLINK
  Px4Lite_GnssUplinkInit(now_ms);
#endif
#if PX4LITE_ENABLE_RPI_GNSS_RAW_UPLINK
  Px4Lite_GnssRawUplinkInit(now_ms);
#endif
#if PX4LITE_ENABLE_RPI_BMI088_UPLINK
  Px4Lite_Bmi088UplinkInit(now_ms);
#endif
  s_rpi_lorastat_count   = 0U;
  s_rpi_loratx_count     = 0U;
  s_rpi_lorarx_count     = 0U;
  s_rpi_ridstat_count    = 0U;
  s_rpi_alarm_count      = 0U;
  s_rpi_log_count        = 0U;
  s_next_rpi_lorastat_ms = now_ms + 600U;
  s_next_rpi_loratx_ms   = now_ms + 650U;
  s_next_rpi_lorarx_ms   = now_ms + 700U;
  s_next_rpi_ridstat_ms  = now_ms + 750U;
  s_next_rpi_alarm_ms    = now_ms + 800U;
  s_next_rpi_log_ms      = now_ms + 850U;
  s_rpi_telem_index      = 0U;
  {
    uint8_t rpi_i;
    /* RPi 遥测各项首发时间错开，避免同一 CommTask 周期挤在一起；周期沿用 LoRa 同值。 */
    for (rpi_i = 0U; rpi_i < MAV_TX_RPI_TELEM_COUNT; ++rpi_i) {
      s_rpi_telem_next_ms[rpi_i] = now_ms + 800U + ((uint32_t)rpi_i * 30U);
      s_rpi_telem_success[rpi_i] = 0U;
    }
  }
#endif

  s_next_heartbeat_ms   = now_ms + 100U;
  s_next_sys_status_ms  = now_ms + 300U;
  s_lab_group_active=0U; s_next_basic_id_ms=now_ms+200U;
  Px4Lite_LoraLabInit(now_ms);
  memset(s_pending_ack, 0, sizeof(s_pending_ack));
#if PX4LITE_ENABLE_CNS_CONTROL
  memset(s_cns_ack, 0, sizeof(s_cns_ack));
  s_cns_ack_read = 0U; s_cns_ack_write = 0U; s_cns_ack_count = 0U;
  s_cns_ack_overflow = 0U; s_cns_ack_expired = 0U;
#endif
  /* 通信初始化/恢复不得清空由 Control、Estimator、Business 共写的事件环。 */
  return PX4LITE_OK;
}

/** @brief 将测试报文中的 uint32 逐字节按小端写入，允许非对齐偏移。 */
static void MavTx_LabPutU32(uint8_t *out, uint32_t value)
{
  MavTx_TunPutU16(out, (uint16_t)value);
  MavTx_TunPutU16(out + 2U, (uint16_t)(value >> 16));
}

/**
 * @brief 提交一帧定长的无签名 MAVLink2 测试包。调用者负责实验模式与轮次管理。
 * @details 只借用 CommTask 独占的编码缓冲。先把用户区打包进 s_message，再复用 s_frame
 *          生成串口帧。定点地址由 E22 消费，不作为 MAVLink 系统号或组件号。
 */
Px4Lite_Result_t Px4Lite_MavlinkSendLabTest(uint16_t target, uint8_t channel, uint16_t length,
                                          uint32_t round_id, uint32_t sequence, uint32_t now_ms)
{
  mavlink_status_t tx;
  mavlink_status_t *link;
  Px4Lite_Result_t result;
  uint8_t source, payload_length;
  if ((target != 1U && target != 2U && target != UINT16_MAX) ||
      (channel != 23U && channel != 26U && channel != 29U && channel != 32U) ||
      (length != 32U && length != 64U && length != 96U && length != 128U)) { return PX4LITE_INVALID_PARAM; }
  if (!s_tx_enabled) { return PX4LITE_NOT_READY; }
  if (!Px4Lite_LoRaIsTxIdle()) { return PX4LITE_BUSY; }

  /* 无签名 MAVLink2 头和校验共 12 字节，TUNNEL 固定字段再占 5 字节。
     最短帧以非零长度收尾，长帧以非零填充收尾，避免协议裁掉尾部零字节。 */
  payload_length = (uint8_t)(length - MAVLINK_NUM_NON_PAYLOAD_BYTES - 5U);
  source = Px4Lite_IdentityGetMavlinkSystemId();
  memset(s_frame, 0, MAVLINK_MSG_TUNNEL_FIELD_PAYLOAD_LEN);
  s_frame[0] = source;
  s_frame[1] = (uint8_t)target;
  MavTx_LabPutU32(s_frame + 2U, round_id);
  MavTx_LabPutU32(s_frame + 6U, sequence);
  MavTx_LabPutU32(s_frame + 10U, now_ms);
  s_frame[14] = (uint8_t)length;
  memset(s_frame + 15U, 0xA5, payload_length - 15U);

  /* 用独立的无签名编码状态试编，只在驱动接受后提交 LoRa 序号。 */
  link = mavlink_get_channel_status(MAV_TX_LORA_CHANNEL);
  memset(&tx, 0, sizeof(tx));
  tx.current_tx_seq = link->current_tx_seq;
  (void)mavlink_msg_tunnel_pack_status(source, PX4LITE_MAVLINK_COMPONENT_ID, &tx, &s_message,
      0U, 0U, PX4LITE_LORA_TEST_TUNNEL_TYPE, payload_length, s_frame);
  if (mavlink_msg_to_send_buffer(s_frame + 3U, &s_message) != length) { return PX4LITE_IO_ERROR; }
  s_frame[0] = (uint8_t)(target >> 8);
  s_frame[1] = (uint8_t)target;
  s_frame[2] = channel;
  result = Px4Lite_LoRaSend(s_frame, (uint16_t)(length + 3U));
  if (result == PX4LITE_OK) { link->current_tx_seq = tx.current_tx_seq; }
  return result;
}

/** @brief LoRa 只调度三项基础广播与当前实验组，RPi 独立目录保持原行为。 */
Px4Lite_Result_t Px4Lite_MavlinkTxRun(uint32_t now_ms)
{
  Px4Lite_Result_t result;
  Px4Lite_LabData_t data;
  s_send_target=MAV_TX_TARGET_LORA;
  if(!s_tx_enabled) { return PX4LITE_IDLE; }
  if(!Px4Lite_LoRaIsTxIdle()) { return PX4LITE_BUSY; }
  if(MavTx_TimeReached(now_ms,s_next_heartbeat_ms)) {
    result=MavTx_SendHeartbeat(now_ms); s_next_heartbeat_ms=now_ms+((result==PX4LITE_OK)?PX4LITE_LORA_LAB_HEARTBEAT_MS:100U); return result;
  }
  if(MavTx_TimeReached(now_ms,s_next_basic_id_ms)) {
    result=MavTx_SendBasicIdentity(now_ms); s_next_basic_id_ms=now_ms+((result==PX4LITE_OK)?PX4LITE_LORA_LAB_IDENTITY_MS:100U); return result;
  }
  if(MavTx_TimeReached(now_ms,s_next_sys_status_ms)) {
    result=MavTx_SendSystemStatus(now_ms); s_next_sys_status_ms=now_ms+PX4LITE_LORA_LAB_STATUS_MS; return result;
  }
  if(!Px4Lite_LoraLabPending(&data)) { return PX4LITE_IDLE; }
  if(!s_lab_group_active) {
    result=MavTx_PrepareLabGroup(data,now_ms);
    if(result!=PX4LITE_OK) { Px4Lite_LoraLabTxResult(result,1U,now_ms); return PX4LITE_IDLE; }
  }
  if(Px4Lite_ElapsedMs(now_ms,s_lab_group_ms)>2000U) {
    Px4Lite_MavlinkCancelLabGroup(); Px4Lite_LoraLabTxResult(PX4LITE_STALE,1U,now_ms); return PX4LITE_IDLE;
  }
  switch(s_lab_group_data) {
    case PX4LITE_LAB_GNSS: result=MavTx_SendGpsRaw(now_ms); break;
    case PX4LITE_LAB_ATTITUDE: result=MavTx_SendAttitude(now_ms); break;
    case PX4LITE_LAB_POWER:
      result=(s_lab_group_part==0U)?MavTx_SendBatteryStatus(now_ms):MavTx_SendBattery2(now_ms); break;
    default: result=(s_lab_group_part==0U)?MavTx_SendScaledPressure(now_ms):MavTx_SendEnvHumidity(now_ms); break;
  }
  if(result==PX4LITE_BUSY) { return result; }
  if(result==PX4LITE_OK) {
    s_lab_group_part++;
    if(s_lab_group_part>=s_lab_group_end) { s_lab_group_active=0U; }
  } else { s_lab_group_active=0U; }
  Px4Lite_LoraLabTxResult(result,(uint8_t)!s_lab_group_active,now_ms); return PX4LITE_IDLE;
}

Px4Lite_Result_t Px4Lite_MavlinkTxRunRpi(uint32_t now_ms)
{
#if PX4LITE_ENABLE_RPI_MAVLINK
  const MavTx_Item_t *item;
  Px4Lite_Result_t result;
  uint8_t checked;
  uint8_t idx;
  uint8_t lane_checked;

  /* 整趟都发往 RPi 出口(USART6)。RPi 帧先复用 COMM_0 编码，再由 SendRpiExclusive
     回退 LoRa 序号并改 compid=193，故既不依赖 LoRa 空口/服务状态，也不消耗 LoRa 通道序号。 */
  s_send_target = MAV_TX_TARGET_RPI;

#if PX4LITE_ENABLE_RPI_GNSS_RAW_UPLINK
  /* 回收只维护队列，不发送或启动CRC；H1/B1/ACK持续占用时也不无限pin住旧帧。 */
  Px4Lite_GnssRawUplinkPollTimeout(now_ms);
#endif

  /* 已受理CNS命令不能被实验回显饿死；本帧仍在当前实际速率完整同步发送。 */
#if PX4LITE_ENABLE_CNS_CONTROL
  result = MavTx_SendCnsAck(now_ms);
  if (result != PX4LITE_IDLE) { return result; }
#endif
  /* 没有CNS受理时保留切速率/H1优先序；切速率接受帧完整发送后才应用B1。 */
  result = MavTx_SendRpiBaudSwitchResponse();
  if ((result == PX4LITE_OK) || (result == PX4LITE_BUSY) ||
      (result == PX4LITE_IO_ERROR) || (result == PX4LITE_INVALID_PARAM)) { return result; }

  /* H1 回显仍优先于周期遥测和普通 ACK。 */
  result = MavTx_SendRpiH1EchoResponse();
  if ((result == PX4LITE_OK) || (result == PX4LITE_BUSY) ||
      (result == PX4LITE_IO_ERROR) || (result == PX4LITE_INVALID_PARAM)) { return result; }

  result = MavTx_SendPendingAck(MAV_TX_ACK_SLOT_RPI, now_ms);
  if ((result == PX4LITE_OK) || (result == PX4LITE_BUSY) || (result == PX4LITE_IO_ERROR)) { return result; }

  /* USART6 出口不受 5G/RPICELL 状态门控：两端周期帧相互独立，5G 状态只驱动显示，遥测持续发送。
     树莓派 5G 未通/断流时也不停(见《STM32与树莓派链路周期通信约定》§2/§4/§7、§8.6)。 */

  /* BMI启用时五路共用一次UART提交预算，所有流保留轮转机会；不追赶采样历史。 */
  for(lane_checked=0U;lane_checked<MAV_TX_RPI_LANE_COUNT;lane_checked++) {
    uint8_t turn=s_rpi_extra_turn;s_rpi_extra_turn=(uint8_t)((turn+1U)%MAV_TX_RPI_LANE_COUNT);
#if PX4LITE_ENABLE_RPI_BMI088_UPLINK
    if(turn==4U) {
      result=MavTx_SendRpiBmi088Uplink(now_ms);
      if(result!=PX4LITE_IDLE && result!=PX4LITE_NOT_READY) { return result; }
      continue;
    }
#endif
    if(turn==3U) {
      result=MavTx_SendRpiGnssRawUplink(now_ms);
      if(result!=PX4LITE_IDLE && result!=PX4LITE_NOT_READY){return result;}
      continue;
    }
    if(turn==2U) {
      result=MavTx_SendRpiGnssUplink(now_ms);
      if(result!=PX4LITE_IDLE && result!=PX4LITE_NOT_READY) { return result; }
      continue;
    }
    if(turn==0U) {
      for(checked=0U;checked<MAV_TX_RPI_TELEM_COUNT;checked++) {
        idx=s_rpi_telem_index;item=&s_mav_tx_rpi_telem_catalog[idx];
        s_rpi_telem_index=(uint8_t)((idx+1U)%MAV_TX_RPI_TELEM_COUNT);
        if(!item->enabled || !MavTx_ItemAllowed(item,now_ms) || !MavTx_TimeReached(now_ms,s_rpi_telem_next_ms[idx])) { continue; }
        result=item->encode(now_ms);
        MavTx_RecordResult(result,now_ms,MavTx_RpiItemPeriodMs(item,now_ms),&s_rpi_telem_next_ms[idx],item->message_id,&s_rpi_telem_success[idx]);
        if(result==PX4LITE_OK || result==PX4LITE_BUSY || result==PX4LITE_IO_ERROR) { return result; }
      }
    } else {
      for(checked=0U;checked<MAV_TX_RPI_CATALOG_COUNT;checked++) {
        item=&s_mav_tx_rpi_catalog[s_rpi_catalog_index];
        s_rpi_catalog_index=(uint8_t)((s_rpi_catalog_index+1U)%MAV_TX_RPI_CATALOG_COUNT);
        if(!item->enabled || !MavTx_ItemAllowed(item,now_ms) || !MavTx_TimeReached(now_ms,*item->next_ms)) { continue; }
        result=item->encode(now_ms);
        MavTx_RecordResult(result,now_ms,MavTx_RpiItemPeriodMs(item,now_ms),item->next_ms,item->message_id,item->success_count);
        if(result==PX4LITE_OK && item->on_success!=0) { item->on_success(); }
        if(result==PX4LITE_OK || result==PX4LITE_BUSY || result==PX4LITE_IO_ERROR) { return result; }
      }
    }
  }

  return PX4LITE_IDLE;
#else
  (void)now_ms;
  return PX4LITE_IDLE;
#endif
}

void Px4Lite_MavlinkTxGetStats(Px4Lite_MavlinkTxStats_t *out)
{
  if (out != 0) { *out = s_stats; }
}

/** @brief 旧全局远程查看接口退出，M4 仅本地二级页面观察。 */
Px4Lite_Result_t Px4Lite_MavlinkStartRemoteView(uint8_t target_node_id,uint32_t now_ms)
{ (void)target_node_id; (void)now_ms; return PX4LITE_NOT_READY; }
/** @brief 旧查看租约退出，不改变教学发送状态。 */
Px4Lite_Result_t Px4Lite_MavlinkStopRemoteView(uint8_t target_node_id,uint32_t now_ms)
{ (void)target_node_id; (void)now_ms; return PX4LITE_NOT_READY; }
/** @brief 拒绝旧 LoRa 远程租约请求。 */
Px4Lite_Result_t Px4Lite_MavlinkAcceptRemoteViewRequest(uint8_t requester_node_id,uint32_t lease_ms,uint32_t now_ms)
{ (void)requester_node_id; (void)lease_ms; (void)now_ms; return PX4LITE_NOT_READY; }
/** @brief 旧查看停止命令不产生发送副作用。 */
void Px4Lite_MavlinkAcceptRemoteViewStop(uint8_t requester_node_id,uint32_t now_ms)
{ (void)requester_node_id; (void)now_ms; }

void Px4Lite_MavlinkSetTxEnabled(uint8_t enabled)
{
  s_tx_enabled = (enabled != 0U) ? 1U : 0U;
}

uint8_t Px4Lite_MavlinkGetTxEnabled(void)
{
  return s_tx_enabled;
}

void Px4Lite_MavlinkQueueCommandAck(uint16_t command, uint8_t result, uint8_t target_system, uint8_t target_component, Px4Lite_MavlinkLink_t link)
{
  MavTx_QueueAck(command, result, target_system, target_component, link);
}

/** @brief 保留一个安全撤收应答位置；comm任务是CNS FIFO的唯一读写者。 */
uint8_t Px4Lite_MavlinkCnsAckAvailable(void)
{
#if PX4LITE_ENABLE_CNS_CONTROL
  return (uint8_t)(s_cns_ack_count < PX4LITE_CNS_ACK_QUEUE_DEPTH - 1U);
#else
  return 0U;
#endif
}

/** @brief 新受理只追加到队尾；容量不足不覆盖旧请求，急停可使用最后保留项。 */
Px4Lite_Result_t Px4Lite_MavlinkQueueCnsAck(uint16_t command, uint8_t result,
    uint8_t reason, uint8_t target_system, uint32_t token, uint32_t now_ms)
{
#if PX4LITE_ENABLE_CNS_CONTROL
  MavTx_CnsAck_t *pending;
  if (s_cns_ack_count >= PX4LITE_CNS_ACK_QUEUE_DEPTH ||
      (command != 31090U && command != 31094U && !Px4Lite_MavlinkCnsAckAvailable())) {
    ++s_cns_ack_overflow; return PX4LITE_BUSY;
  }
  pending = &s_cns_ack[s_cns_ack_write];
  pending->command = command; pending->result = result; pending->reason = reason;
  pending->target_system = target_system; pending->token = token; pending->queued_ms = now_ms;
  s_cns_ack_write = (uint8_t)((s_cns_ack_write + 1U) % PX4LITE_CNS_ACK_QUEUE_DEPTH);
  ++s_cns_ack_count;
  return PX4LITE_OK;
#else
  (void)command; (void)result; (void)reason; (void)target_system; (void)token; (void)now_ms;
  return PX4LITE_NOT_READY;
#endif
}

/** @brief RPi 命令应答计数，退出旧 LoRa 请求重试状态。 */
void Px4Lite_MavlinkRecordCommandAck(uint16_t command,uint8_t result,uint32_t now_ms)
{ (void)command; (void)result; (void)now_ms; s_stats.command_ack_rx_count++; }
