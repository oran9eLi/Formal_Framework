/**
 * @file px4lite_mavlink_tx.h
 * @brief Framework 快照到 MAVLink 遥测帧的编码和发送调度接口。
 *
 * @details
 * 本模块从 Framework topic 读取快照，按低速 LoRa 链路预算调度 MAVLink 消息。
 * 通信层禁止直接发送 C 结构体内存，所有 MAVLink 消息必须逐字段编码。
 */

#ifndef PX4LITE_MAVLINK_TX_H
#define PX4LITE_MAVLINK_TX_H

#include <stdint.h>
#include "px4lite_types.h"

/**
 * @brief MAVLink 遥测发送统计。
 */
typedef struct {
  uint32_t heartbeat_count;        /**< HEARTBEAT 已调度次数。 */
  uint32_t gps_raw_count;          /**< GPS_RAW_INT 已调度次数。 */
  uint32_t gnss_detail_count;      /**< GNSS 详情或状态文本已调度次数。 */
  uint32_t attitude_count;         /**< ATTITUDE 已调度次数。 */
  uint32_t position_count;         /**< GLOBAL_POSITION_INT 已调度次数。 */
  uint32_t sys_status_count;       /**< SYS_STATUS 已调度次数。 */
  uint32_t module_state_count;     /**< MODSTAT0/MODSTAT1 NAMED_VALUE_INT 已调度次数。 */
  uint32_t battery_status_count;   /**< BATTERY_STATUS 已调度次数。 */
  uint32_t scaled_pressure_count;  /**< SCALED_PRESSURE 已调度次数。 */
  uint32_t statustext_count;       /**< STATUSTEXT 已调度次数。 */
  uint32_t command_count;          /**< COMMAND_LONG 已调度次数。 */
  uint32_t command_ack_tx_count;   /**< COMMAND_ACK 已发送次数。 */
  uint32_t command_ack_rx_count;   /**< COMMAND_ACK 已接收次数。 */
  uint32_t no_data_count;          /**< 因无可用 topic 数据跳过发送的次数。 */
  uint32_t stale_count;            /**< 因 topic 数据过期跳过发送的次数。 */
  uint32_t busy_count;             /**< 因 LoRa 发送忙跳过发送的次数。 */
  uint32_t error_count;            /**< 编码或发送提交错误次数。 */
  /* GPS/详情/姿态/电池/气压的去重序号已按发送目标(LoRa/RPi)拆到 px4lite_mavlink_tx.c
     内的 s_last_*_sequence[2]，不再放本共享结构，避免两链路互相误判"已发"而漏帧。 */
  uint32_t last_alarm_sequence;    /**< 最近发送告警对应的 topic sequence(仅 LoRa 出口用)。 */
  uint32_t last_message_id;        /**< 最近调度的 MAVLink message id。 */
} Px4Lite_MavlinkTxStats_t;

/**
 * @brief 初始化 MAVLink 遥测调度器。
 *
 * @param[in] now_ms 当前系统毫秒时间，用于初始化发送周期 deadline。
 *
 * @return 初始化结果。
 * @retval PX4LITE_OK 初始化成功。
 */
Px4Lite_Result_t Px4Lite_MavlinkTxInit(uint32_t now_ms);

/**
 * @brief 执行一次遥测调度周期，最多提交一帧。
 *
 * @param[in] now_ms 当前系统毫秒时间。
 *
 * @return 调度结果。
 * @retval PX4LITE_OK 已成功提交一帧。
 * @retval PX4LITE_BUSY LoRa 仍有上一帧在发送。
 * @retval PX4LITE_IO_ERROR 编码或发送提交失败。
 * @retval PX4LITE_IDLE 本周期没有到期且可发送的消息。
 *
 * @note 本函数由 comm 任务周期调用，不在 ISR 中调用。topic 暂无数据或过期时
 * 会更新统计并尝试下一个调度 slot，通常不会直接把 NOT_READY/STALE 返回给调用方。
 */
Px4Lite_Result_t Px4Lite_MavlinkTxRun(uint32_t now_ms);

#define PX4LITE_LORA_TEST_TUNNEL_TYPE 0x8050U /**< 课堂单包测试专用的本地 MAVLink2 TUNNEL 类型。 */

/**
 * @brief CommTask 向已配置定点传输的无线模块提交一帧测试数据。
 * @param[in] target 无线目标地址，1 为 A，2 为 B，0xFFFF 为广播。
 * @param[in] channel 当前型号可选的课堂信道，须与接收端一致。
 * @param[in] length 完整 MAVLink2 帧长可选 32、64、96 字节；E22 另支持 128 字节。定点寻址前缀另占 3 字节。
 * @param[in] round_id 本轮标识，由调用者分配。
 * @param[in] sequence 轮内序号，由调用者在成功提交后推进。
 * @param[in] now_ms 本机提交时间，单位 ms。
 * @return OK 仅表示驱动已接受；禁发返回 NOT_READY，链路忙返回 BUSY，参数错误返回 INVALID_PARAM。
 * @details TUNNEL 用户区偏移 0 为本机系统号，1 为目标码 1/2/255，2、6、10 分别为
 *          小端 uint32 轮号、序号、毫秒时间，14 为完整帧长，15 起填充 0xA5。
 */
Px4Lite_Result_t Px4Lite_MavlinkSendLabTest(uint16_t target, uint8_t channel, uint16_t length,
                                          uint32_t round_id, uint32_t sequence, uint32_t now_ms);

/**
 * @brief 调度树莓派专属出口(LORASTAT/RIDSTAT/告警表/日志表)一帧。
 *
 * @param[in] now_ms 当前系统时间，单位 ms。
 *
 * @retval PX4LITE_OK 本周期提交了一帧 RPi 专属数据。
 * @retval PX4LITE_IDLE 无到期 RPi 专属数据。
 *
 * @note 与 Px4Lite_MavlinkTxRun 分离：只写 USART6，不依赖 LoRa 服务状态或半双工
 * 空闲，须由 comm 任务无条件周期调用，保证 LoRa 忙/掉线时 RPi 全量出口不断流。
 * PX4LITE_ENABLE_RPI_MAVLINK 关闭时为空操作。
 */
Px4Lite_Result_t Px4Lite_MavlinkTxRunRpi(uint32_t now_ms);

/**
 * @brief 复制当前 MAVLink 发送统计。
 *
 * @param[out] out 输出缓冲区，不能为 NULL。
 *
 * @note 本函数只复制内存统计，不访问 LoRa 硬件。
 */
void Px4Lite_MavlinkTxGetStats(Px4Lite_MavlinkTxStats_t *out);

Px4Lite_Result_t Px4Lite_MavlinkStartRemoteView(uint8_t target_node_id, uint32_t now_ms);
Px4Lite_Result_t Px4Lite_MavlinkStopRemoteView(uint8_t target_node_id, uint32_t now_ms);
Px4Lite_Result_t Px4Lite_MavlinkAcceptRemoteViewRequest(uint8_t requester_node_id, uint32_t lease_ms, uint32_t now_ms);
void Px4Lite_MavlinkAcceptRemoteViewStop(uint8_t requester_node_id, uint32_t now_ms);
void Px4Lite_MavlinkSetTxEnabled(uint8_t enabled);
uint8_t Px4Lite_MavlinkGetTxEnabled(void);
/**
 * @brief 排队一条 COMMAND_ACK。
 *
 * @param[in] command ACK 对应的 MAVLink 命令号。
 * @param[in] result MAVLink ACK 结果枚举值。
 * @param[in] target_system ACK 目标 system id，取命令来源 sysid。
 * @param[in] target_component ACK 目标 component id，取命令来源 compid。
 * @param[in] link ACK 出口链路，取收到命令的链路。
 */
void Px4Lite_MavlinkQueueCommandAck(uint16_t command, uint8_t result, uint8_t target_system, uint8_t target_component, Px4Lite_MavlinkLink_t link);
/** @brief 查询CNS受理FIFO是否可新增一条；仅comm任务调用，不消费容量。 */
uint8_t Px4Lite_MavlinkCnsAckAvailable(void);
/**
 * @brief 排队CNS受理应答，保持FIFO且不覆盖已受理请求；仅comm任务调用。
 * @param[in] command 原请求命令号。
 * @param[in] result MAV_RESULT受理结果，范围0～4。
 * @param[in] reason 文档细分原因，范围0～5；接受为0。
 * @param[in] target_system 来源动态系统号，目标组件固定为191。
 * @param[in] token 已接受动作的Control令牌，拒绝为0。
 * @param[in] now_ms 排队时刻，单位真实ms。
 * @return OK已排队，BUSY队满；没有执行或重试电机动作的副作用。
 */
Px4Lite_Result_t Px4Lite_MavlinkQueueCnsAck(uint16_t command, uint8_t result,
    uint8_t reason, uint8_t target_system, uint32_t token, uint32_t now_ms);
void Px4Lite_MavlinkRecordCommandAck(uint16_t command, uint8_t result, uint32_t now_ms);

/* 前向声明 MAVLink 消息结构标签，避免在本头引入 common/mavlink.h(保持与 types.h 同层)。 */
struct __mavlink_message;

/**
 * @brief 把一帧已编码的 MAVLink 消息镜像到树莓派 USART1(compid 193, RPi 独立连续序号)。
 *
 * @details
 * 供 RemoteID 发送器把 OPEN_DRONE_ID_* 身份帧同步给树莓派链路，复用 RPi 侧现成的
 * OpenDroneID 解码。函数临时改写 msg 的 compid/seq/checksum 并在返回前恢复，不影响
 * 调用方对该帧的后续使用；只写 USART1，不触碰 LoRa/COMM_0 通道序号。
 * 仅在 PX4LITE_ENABLE_RPI_MAVLINK 为真时存在实体。
 */
Px4Lite_Result_t Px4Lite_MavlinkTxMirrorToRpi(struct __mavlink_message *msg);

/** @brief 取消尚未提交的实验组，已入驱动的单帧仍完成收尾。 */
void Px4Lite_MavlinkCancelLabGroup(void);
/** @brief CommTask 在 Start/Send 准入时核对当前新鲜数据，不编码或发送。 */
Px4Lite_Result_t Px4Lite_MavlinkLabDataReady(uint8_t data,uint32_t now_ms);
#endif
