/**
 * @file lora_e22_config.h
 * @brief Driver 层数传模块参数事务接口；保留历史 API，由 CommTask 独占调用。
 * @details 不包含 Framework/HAL；正常发送与配置互斥，参数来自真实读回。
 */
#ifndef LORA_E22_CONFIG_H
#define LORA_E22_CONFIG_H
#include <stdint.h>
/** @brief 配置事务结果；PROFILE 表示真实读回与当前预设不同。 */
typedef enum { LORA_CFG_UNKNOWN=0, LORA_CFG_BUSY, LORA_CFG_READY, LORA_CFG_PROFILE,
  LORA_CFG_TIMEOUT, LORA_CFG_IO, LORA_CFG_VERIFY } Lora_ConfigResult_t;
/** @brief 无线模块配置与事务快照；所有实际参数共用 channel_known 有效标志。 */
typedef struct {
  uint32_t generation; /**< 完成序号，按事务完成递增。 */
  uint32_t request_id; /**< 当前事务号；启动读和显式写各自递增。 */
  uint32_t completed_request_id; /**< 最近结束的事务号，包括失败/会话中止。 */
  Lora_ConfigResult_t completed_result; /**< 最近结束事务结果，不被启动读取覆盖。 */
  uint8_t completed_write; /**< 1 表示最近结束事务为显式 CH 写请求。 */
  uint8_t completed_channel; /**< 最近结束写事务的目标 CH。 */
  uint32_t uart_done; /**< 本次上电 UART TC 次数，包括基础/实验/配置命令。 */
  uint32_t module_idle; /**< 正常发送后 AUX 空闲计数，不证明对端收到。 */
  uint8_t busy; /**< 1 表示正在配置。 */
  uint8_t ready; /**< 基础参数和正常模式有效，发射另须通过 Lora_E22_ConfigReady 的功率检查。 */
  uint8_t channel_known; /**< 1 表示信道及其余实际参数来自同一次有效读回。 */
  uint8_t channel; /**< 模块实际信道号；未知时不展示数值。 */
  uint32_t center_khz; /**< 信道中心频率，kHz。 */
  uint32_t uart_baud; /**< 模块正常模式串口速率，bit/s。 */
  uint32_t air_bps; /**< 空中速率，bit/s；T12S 连传自适应时无固定值，记 0。 */
  uint16_t radio_address; /**< 模块地址，区别于 MAVLink Node ID。 */
  uint8_t net_id; /**< E22 网络 ID；T12S 无此寄存器。 */
  uint8_t uart_format; /**< 0 为 8N1，1 为 8O1，2 为 8E1。 */
  uint8_t packet_bytes; /**< E22 可设置的分包长度，字节；T12S 无此寄存器，记 0。 */
  uint8_t tx_power_dbm; /**< 实际读回的发射功率档位，dBm。 */
  uint8_t fixed_transmission; /**< 1 为定点传输，0 为透明传输。 */
  Lora_ConfigResult_t result; /**< 最近事务结果。 */
  uint8_t fixed_verified; /**< 当前定点预设已独立读回，并已确认退回工作模式。 */
  uint8_t lbt_enabled; /**< 有效读回的发送前监听位，1 开启、0 关闭。 */
  uint8_t test_profile; /**< 仅 fixed_verified 有效时使用，0 基准、1 监听、2 低速、3 小分包。 */
} Lora_ConfigSnapshot_t;
/** @brief 每次硬件初始化后启动只读校验，不自动改写参数。 */
void Lora_E22_ConfigInit(uint32_t now_ms);
/** @brief 硬件会话失效时撤销事实，结束旧事务，不保留无界 Busy。 */
void Lora_E22_ConfigInvalidate(void);
/** @brief 显式应用信道：T12S 同时应用课堂串口、空速、功率和寻址预设。 */
int32_t Lora_E22_ConfigRequest(uint8_t channel,uint32_t now_ms);
/** @brief 申请临时定点预设或恢复透明基准，不写入密钥或非易失存储。
 * @param fixed 1 进入定点试验，0 恢复透明基准。
 * @param profile 0 基准、1 监听、2 低速、3 小分包；恢复时忽略。
 * @param now_ms 当前系统毫秒时间。
 * @return 0 已受理、1 正忙、-1 请求无效或会话不可用。最终结果取完成快照。
 */
int32_t Lora_E22_ConfigTestProfile(uint8_t fixed, uint8_t profile, uint32_t now_ms);
/** @brief 有界事务推进；1 忙、0 空闲、-1 正常模式不可确认，需恢复。 */
int32_t Lora_E22_ConfigService(uint32_t now_ms);
/** @brief 获取配置忙标志。 */
uint8_t Lora_E22_ConfigBusy(void);
/** @brief 无线发送准入，配置期间、校验失败、功率未知或超限均为 0。 */
uint8_t Lora_E22_ConfigReady(void);
/** @brief 复制配置事实，调用者不得修改驱动状态。 */
void Lora_E22_CopyConfig(Lora_ConfigSnapshot_t *out);
#endif
