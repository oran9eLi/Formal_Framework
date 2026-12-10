/**
 * @file px4lite_platform.h
 * @brief MCU 平台适配、硬件服务和任务心跳接口。
 *
 * @details
 * Platform Adapter 是 Framework 层接触 BSP 的唯一边界。Framework 其他文件不得
 * 包含 BSP 头文件，也不得直接调用 HAL/BSP。所有 Driver 类型到 Framework 类型的
 * 转换都应在平台适配层完成。
 */

#ifndef PX4LITE_PLATFORM_H
#define PX4LITE_PLATFORM_H

#include "px4lite_types.h"
#include "px4lite_gnss_diagnostics.h"
#include "px4lite_imu_diagnostics.h"

/** @brief sensor所有者初始化可选蜂鸣器；失败不扩大关键启动门禁。 */
Px4Lite_Result_t Px4Lite_PlatformBuzzerInit(void);
/** @brief sensor设置PWM频率，单位Hz，0表示低电平静音；不等待播放。 */
Px4Lite_Result_t Px4Lite_PlatformBuzzerSetFrequency(uint16_t frequency_hz);

/** @brief sensor初始化PC9单线RGB原始输出，失败不影响蜂鸣器或关键启动门禁。 */
Px4Lite_Result_t Px4Lite_PlatformRgbInit(void);
/** @brief sensor释放RGB硬件资源，不代表已向灯珠发送黑帧。 */
void Px4Lite_PlatformRgbDeInit(void);
/** @brief RGB各通道0～255，异步copy提交GRB帧；BUSY时调用者保留最新目标重试。 */
Px4Lite_Result_t Px4Lite_PlatformRgbSetColor(uint8_t red, uint8_t green, uint8_t blue);
/** @brief sensor持续推进DMA完成与有界超时；now_ms必须为平台真实毫秒。 */
Px4Lite_Result_t Px4Lite_PlatformRgbService(uint32_t now_ms);

/**
 * @brief 必须参与 watchdog 门控的任务心跳编号。
 */
typedef enum {
  PX4LITE_HEARTBEAT_SENSOR = 0, /**< sensor 采集任务心跳。 */
  PX4LITE_HEARTBEAT_ESTIMATOR,  /**< estimator 姿态/导航任务心跳。 */
  PX4LITE_HEARTBEAT_HEALTH,     /**< health 健康监控任务心跳。 */
  PX4LITE_HEARTBEAT_SYSTEM,     /**< biz_system 系统业务任务心跳。 */
  PX4LITE_HEARTBEAT_BUSINESS,   /**< biz_acq 业务采集任务心跳。 */
  PX4LITE_HEARTBEAT_DISPLAY,    /**< biz_display 显示业务任务心跳。 */
  PX4LITE_HEARTBEAT_COMM,       /**< comm 通信任务心跳。 */
  PX4LITE_HEARTBEAT_CONTROL,    /**< control 电机控制任务心跳。 */
  PX4LITE_HEARTBEAT_COUNT       /**< 心跳数量，必须保持为最后一项。 */
} Px4Lite_HeartbeatId_t;

/**
 * @brief 获取平台单调毫秒时间。
 *
 * @return 当前系统毫秒时间，单位：ms。
 *
 * @note Framework、Business、Sensor 的 `_ms` 字段应使用该时间基准或
 * `BSP_Time_GetTickMs()`，不得混用 RTOS ticks。
 */
uint32_t Px4Lite_PlatformGetMs(void);

/**
 * @brief 获取平台微秒时间戳。
 *
 * @return 当前平台微秒时间，单位：us。
 *
 * @note 该时间戳由 HAL tick 与 TIM6 组合得到，用于短周期诊断和调试统计。
 */
uint32_t Px4Lite_PlatformGetUs(void);

/**
 * @brief 读取 STM32 硬件唯一 ID。
 *
 * @param[out] uid_words 输出 3 个 32 位 UID word，不能为 NULL。
 * @param[in] word_capacity 输出缓冲区 word 容量，必须大于等于 3。
 *
 * @return 读取结果。
 * @retval PX4LITE_OK 读取成功。
 * @retval PX4LITE_INVALID_PARAM 参数非法。
 *
 * @note UID 是硬件唯一身份，供 5G 云端绑定、RemoteID id_or_mac 和重复 DCDW 编号检测使用。
 */
Px4Lite_Result_t Px4Lite_PlatformGetHardwareUid(uint32_t *uid_words, uint8_t word_capacity);

/**
 * @brief 记录一个必需任务最近一次成功执行时间。
 *
 * @param[in] id 心跳编号，必须小于 `PX4LITE_HEARTBEAT_COUNT`。
 * @param[in] now_ms 当前系统毫秒时间。
 *
 * @note Debug 和 Storage 当前不纳入 watchdog 心跳集合。
 */
void Px4Lite_PlatformHeartbeat(Px4Lite_HeartbeatId_t id, uint32_t now_ms);

/** @brief 仅供任务创建者调度前配置固定槽位；周期/最低期限均为毫秒，重复或非法配置拒绝。 */
Px4Lite_Result_t Px4Lite_PlatformHeartbeatConfigure(Px4Lite_HeartbeatId_t id, uint32_t period_ms, uint32_t min_timeout_ms);


/**
 * @brief 毫秒时基前进且所有必需任务心跳健康时交接或刷新硬件看门狗。
 *
 * @note Health 任务更新本轮心跳后调用。平台同步采集心跳与检查时刻。
 */
void Px4Lite_PlatformWatchdogFeed(void);

/** @brief 调度前封存实际任务集合并启动首轮期限；空集合/重复交接返回 NOT_READY。 */
Px4Lite_Result_t Px4Lite_PlatformWatchdogBeginStartup(uint32_t now_ms);

/**
 * @brief 初始化平台适配层拥有的服务并复位心跳状态。
 *
 * @return 初始化结果。
 * @retval PX4LITE_OK 初始化成功。
 */
Px4Lite_Result_t Px4Lite_PlatformInit(void);

/**
 * @brief 通过平台适配层读取 RTC UTC 日期时间。
 *
 * @param[out] out 输出日期时间，不能为 NULL。
 *
 * @return 读取结果。
 */
Px4Lite_Result_t Px4Lite_PlatformRtcRead(Px4Lite_UtcDateTime_t *out);

/**
 * @brief 通过平台适配层写入 RTC UTC 日期时间。
 *
 * @param[in] date_time 待写入日期时间，不能为 NULL。
 *
 * @return 写入结果。
 */
Px4Lite_Result_t Px4Lite_PlatformRtcWrite(const Px4Lite_UtcDateTime_t *date_time);

/**
 * @brief 通过平台适配层初始化 GNSS BSP 和强类型 GNSS 驱动。
 *
 * @return 初始化结果。
 */
Px4Lite_Result_t Px4Lite_GnssInit(void);
/** @brief sensor 所有者启动或停止 GNSS UART/DMA 会话。 */
Px4Lite_Result_t Px4Lite_GnssSetExperimentEnabled(uint8_t enabled);

/**
 * @brief 将最新 GNSS 驱动快照转换为 Framework GNSS 测量。
 *
 * @param[out] measurement 输出缓冲区，不能为 NULL。
 *
 * @return 转换结果。
 * @retval PX4LITE_OK 成功输出测量。
 * @retval PX4LITE_INVALID_PARAM 参数为空。
 * @retval PX4LITE_IDLE 无新合法帧，仍可读取byte_seen/last_byte_ms，不能发布旧测量。
 * @retval PX4LITE_IO_ERROR 驱动异常，本轮无新测量可发布。
 */
Px4Lite_Result_t Px4Lite_GnssRead(Px4Lite_SensorGnss_t *measurement);

/**
 * @brief 只读复制 GNSS 协议、配置及原始传输诊断，不消费数据或触发收发。
 * @param[out] out 输出副本，不能为 NULL。
 * @return Driver 尚无服务副本时返回 NOT_READY；传输读取失败不抹掉已有 Driver 事实。
 * @note measured_ms 来自 sensor，读取实时 BSP 状态不能续期软件诊断。
 */
Px4Lite_Result_t Px4Lite_GnssCopyDiagnostics(Px4Lite_GnssDiagnostics_t *out);

/** @brief 复制最近UBX NAV-SAT的一页事实；只读缓存，不触发接收或协议配置。 */
Px4Lite_Result_t Px4Lite_GnssCopySatellitePage(uint8_t page, Px4Lite_GnssSatellitePage_t *out);

/**
 * @brief 只读复制某类最新完整GNSS原帧，不消费队列、触发Service或执行硬件I/O。
 * @param slot 0=NAV-PVT，1=NAV-DOP，2=其他UBX/NMEA。
 * @param out 调用者持有的原帧副本；不能为NULL，较大副本应静态持有。
 * @return 无样本或GNSS禁用为NOT_READY，参数错误为INVALID_PARAM，复制成功为OK。
 */
Px4Lite_Result_t Px4Lite_GnssCopyRawFrame(uint8_t slot, Px4Lite_GnssRawFrame_t *out);

/**
 * @brief 启动已配置IMU的初始化；BMI088由sensor周期继续推进配置与验证。
 *
 * @return 初始化结果。
 */
Px4Lite_Result_t Px4Lite_ImuInit(void);

/**
 * @brief 将所选IMU新鲜完整样本转换为Framework统一单位及机体系轴向。
 *
 * @param[out] measurement 输出缓冲区，不能为 NULL。
 *
 * @return 转换结果。
 */
Px4Lite_Result_t Px4Lite_ImuRead(Px4Lite_SensorImu_t *measurement);

/** @brief 只读复制sensor缓存的IMU诊断；不调用驱动Service或访问总线。 */
Px4Lite_Result_t Px4Lite_ImuCopyDiagnostics(Px4Lite_ImuDiagnostics_t *out);

/**
 * @brief 初始化 BME280 气压计/环境驱动。
 *
 * @return 初始化结果。
 */
Px4Lite_Result_t Px4Lite_BaroInit(void);

/**
 * @brief 将最新 BME280 快照转换为 Framework 气压计测量。
 *
 * @param[out] measurement 输出缓冲区，不能为 NULL。
 * @param[in] start_measurement 非零允许启动新测量；等待中的测量每个 sensor 周期均推进。
 *
 * @return 转换结果。
 */
Px4Lite_Result_t Px4Lite_BaroRead(Px4Lite_SensorBaro_t *measurement, uint8_t start_measurement);

/**
 * @brief 初始化电源检测 ADC 驱动。
 *
 * @return 初始化结果。
 */
Px4Lite_Result_t Px4Lite_BatteryInit(void);

/**
 * @brief 将最新电源驱动快照转换为 Framework 电池状态。
 *
 * @param[out] measurement 输出缓冲区，不能为 NULL。
 *
 * @return 转换结果。
 */
Px4Lite_Result_t Px4Lite_BatteryRead(Px4Lite_BatteryStatus_t *measurement);

/**
 * @brief 将最新第二电池驱动快照转换为 Framework 电池状态。
 *
 * @param[out] measurement 输出缓冲区，不能为 NULL。
 *
 * @return 转换结果。
 */
Px4Lite_Result_t Px4Lite_Battery2Read(Px4Lite_BatteryStatus_t *measurement);

/** @brief 电压参考换算状态；非实测状态使用标称参考并保留具体回退原因。 */
typedef enum {
  PX4LITE_POWER_REF_UNAVAILABLE = 0, /**< 尚无采样。 */
  PX4LITE_POWER_REF_MEASURED,        /**< 工厂校准与内部参考换算通过检查。 */
  PX4LITE_POWER_REF_CAL_INVALID,     /**< 工厂校准码为零、全一或超出12位范围。 */
  PX4LITE_POWER_REF_READ_FAILED,     /**< 内部参考ADC转换失败。 */
  PX4LITE_POWER_REF_RAW_INVALID,     /**< 内部参考原码为零或超出12位范围。 */
  PX4LITE_POWER_REF_VDDA_INVALID     /**< 估算参考电压超出当前ADC时钟允许的供电范围。 */
} Px4Lite_PowerReferenceStatus_t;

/**
 * @brief 第二组主回路同次采样的只读诊断，单位与有效性不依赖Debug开关。
 * @details sensor所有者在采样完成后发布；消费者只能复制，不触发ADC转换。
 *          本结构不作为MAVLink消息或SD列布局，不得直接发送其内存。
 */
typedef struct {
  uint32_t sequence;           /**< 电压采样尝试序号，自然回绕；是否有缓存以Copy返回值判断。 */
  uint32_t sample_time_ms;     /**< sensor采样时刻，单位ms。 */
  uint32_t voltage_raw;        /**< 第二组电压脚平均ADC原码；有效时0..4095，失败记录不得作为电压解释。 */
  uint32_t voltage_pin_mv;     /**< BSP所选第二组电压脚的换算电压，单位mV。 */
  uint32_t voltage_discharge_pin_mv; /**< 所选电压脚弱下拉诊断，单位mV；不是正式电压或物理在位证明。 */
  uint32_t voltage_bsp_mv;     /**< 按分压系数还原的主回路电压，单位mV。 */
  uint32_t voltage_mv;         /**< Driver校准后发布的主回路电压，单位mV。 */
  uint32_t vref_raw;           /**< 同次VREFINT原码；有效时0..4095，非法时保留异常值。 */
  uint32_t vref_cal_raw;       /**< 工厂参考校准原字，保留非法值便于排查。 */
  uint32_t vdda_mv;            /**< 实际参与换算的VDDA，单位mV；可能为回退值。 */
  uint32_t vdda_calculated_mv; /**< 参考原码计算的VDDA，单位mV；尚不能计算时为0。 */
  uint32_t current_pin_mv;     /**< 所选电流脚最近完成或拒绝的诊断缓存，单位mV；current_valid=0时可陈旧，不得当本轮可信电流。 */
  int32_t current_ma;          /**< 本轮Driver输出电流，单位mA。 */
  uint8_t reference_status;    /**< Px4Lite_PowerReferenceStatus_t；不能将回退值冒充实测值。 */
  uint8_t current_valid;       /**< 本轮电流采样成功为1，失败为0。 */
  uint8_t voltage_valid;       /**< 本轮ADC与Driver电压均成功为1；失败的final值不得使用。 */
  uint8_t reserved;            /**< 保留为0。 */
  uint8_t voltage_discharge_enabled; /**< 弱下拉源检查启用为1，0为明确关闭检查的兼容配置。 */
  uint8_t voltage_discharge_checked; /**< 本轮弱下拉dummy转换成功为1；仅此字段不能证明接头存在。 */
} Px4Lite_PowerDiagnostics_t;

/**
 * @brief 原子复制第二组主回路最近采样尝试诊断，不访问ADC或Driver私有变量。
 * @param[out] out 输出副本，不能为NULL。
 * @return 尚无样本或第二组关闭返回NOT_READY；空指针返回INVALID_PARAM。
 * @note 数据年龄由调用者用当前毫秒时间减sample_time_ms判断，读取不续期。
 */
Px4Lite_Result_t Px4Lite_Battery2CopyDiagnostics(Px4Lite_PowerDiagnostics_t *out);

/**
 * @brief 初始化电机 PWM 输出并强制进入安全脉宽。
 *
 * @return 初始化结果。
 *
 * @note 本接口是 Framework 访问 BSP PWM 的唯一入口。
 */
Px4Lite_Result_t Px4Lite_MotorInit(void);

/**
 * @brief 写入单路电机 PWM 高电平脉宽。
 *
 * @param[in] channel 电机通道，范围 0 到 `PX4LITE_MOTOR_COUNT - 1`。
 * @param[in] pulse_us 高电平脉宽，单位：us。
 *
 * @return 写入结果。
 */
Px4Lite_Result_t Px4Lite_MotorWritePulseUs(uint8_t channel, uint16_t pulse_us);

/**
 * @brief 将所有电机输出强制写为 ESC 最小脉宽。
 *
 * @return 写入结果。
 */
Px4Lite_Result_t Px4Lite_MotorDisarmAll(void);

/**
 * @brief 板载按键逻辑编号。
 */
typedef enum {
  PX4LITE_BUTTON_WKUP = 0, /**< WKUP 按键。 */
  PX4LITE_BUTTON_KEY0,     /**< KEY0 按键。 */
  PX4LITE_BUTTON_KEY1,     /**< KEY1 按键，当前作为电机急停输入。 */
  PX4LITE_BUTTON_KEY2,     /**< KEY2 按键。 */
  PX4LITE_BUTTON_COUNT     /**< 按键数量。 */
} Px4Lite_ButtonId_t;

/**
 * @brief 读取板载按键是否处于按下状态。
 *
 * @param[in] button 按键编号。
 *
 * @return 1 表示按下，0 表示未按下或编号非法。
 */
uint8_t Px4Lite_ButtonPressed(Px4Lite_ButtonId_t button);

/**
 * @brief 初始化 LoRa E22 通信驱动。
 *
 * @return 初始化结果。
 */
Px4Lite_Result_t Px4Lite_LoRaInit(void);
/** @brief Comm 停止 LoRa UART/DMA 会话，保留 UART6 通信。 */
void Px4Lite_LoRaPause(void);

/**
 * @brief 执行 LoRa 驱动周期服务。
 *
 * @param[in] now_ms 当前系统毫秒时间。
 *
 * @return 服务结果。
 *
 * @note 本函数由 comm 任务调用，用于处理 RX、TX 完成和延迟 reinit。
 */
Px4Lite_Result_t Px4Lite_LoRaService(uint32_t now_ms);

/**
 * @brief 发送一帧 LoRa/MAVLink 数据。
 *
 * @param[in] data 待发送字节缓冲区，不能为 NULL。
 * @param[in] len 待发送长度，单位：byte。
 *
 * @return 发送提交结果。
 * @retval PX4LITE_OK 数据已被驱动异步复制并进入发送流程。
 * @retval PX4LITE_BUSY 上一帧仍在发送中。
 * @retval PX4LITE_INVALID_PARAM 参数为空或长度非法。
 * @retval PX4LITE_IO_ERROR 底层发送提交失败。
 *
 * @note `PX4LITE_OK` 不表示空口发送完成；真正完成以 UART DMA TC 回调统计为准。
 * 调用方在返回 OK 后可以立即复用自己的输入缓冲区。
 */
Px4Lite_Result_t Px4Lite_LoRaSend(const uint8_t *data, uint16_t len);

/**
 * @brief 查询 LoRa 发送通道当前是否空闲，可以立即提交下一帧。
 * @return 1 表示空闲，0 表示上一帧仍在发送中。
 */
uint8_t Px4Lite_LoRaIsTxIdle(void);

/**
 * @brief 初始化 ESP32-S3 RemoteID UART4 发送通道。
 *
 * @return 初始化结果。
 * @retval PX4LITE_OK 初始化成功。
 * @retval PX4LITE_IO_ERROR BSP 初始化失败。
 */
Px4Lite_Result_t Px4Lite_RemoteIdInit(void);

/**
 * @brief 查询 RemoteID 本地 UART4/DMA 发送通道是否已初始化。
 *
 * @return 1 表示 STM32 本地发送通道可用，0 表示尚未初始化或初始化失败。
 *
 * @note 本函数不证明 ESP32-S3 已经接收数据或完成 BLE/Wi-Fi 广播。
 */
uint8_t Px4Lite_RemoteIdIsReady(void);

/**
 * @brief 查询本机 ESP32(RemoteID)硬件是否在位。
 *
 * @return 1 表示 ESP32 已插并上电(PC8 高)，0 表示未插/未上电或模块关闭。
 *
 * @note 该状态直接来自 PC8 硬件电平，是 RemoteID 自检灯色的唯一判据。
 */
uint8_t Px4Lite_RemoteIdIsPresent(void);

/**
 * @brief 中止当前 RemoteID UART4 DMA 发送。
 *
 * @note 仅用于发送超时或恢复路径，调用者必须在 comm task 或初始化路径中使用。
 */
void Px4Lite_RemoteIdAbortTx(void);

/**
 * @brief 通过平台适配层发送一帧 RemoteID MAVLink 数据。
 *
 * @param[in] data 待发送字节缓冲区，不能为 NULL。
 * @param[in] len 待发送长度，单位 byte。
 *
 * @return 发送提交结果。
 * @retval PX4LITE_OK 数据已被底层异步复制并进入发送流程。
 * @retval PX4LITE_BUSY 上一帧仍在发送。
 * @retval PX4LITE_INVALID_PARAM 参数非法。
 * @retval PX4LITE_IO_ERROR 底层发送提交失败。
 */
Px4Lite_Result_t Px4Lite_RemoteIdSend(const uint8_t *data, uint16_t len);

/** @brief Comm 初始化 UART6 及其通用累计统计；不在页面切换时调用。 */
Px4Lite_Result_t Px4Lite_RpiMavlinkInit(void);
/** @brief 仅由 Comm 复制 UART6 配置/原始收发/解析事实，不消费 RX 或触发总线 I/O。 */
Px4Lite_Result_t Px4Lite_RpiMavlinkCopyMonitor(Px4Lite_SerialMonitor_t *out);
Px4Lite_Result_t Px4Lite_RpiMavlinkSend(const uint8_t *data, uint16_t len);
Px4Lite_Result_t Px4Lite_RpiMavlinkService(uint32_t now_ms);
Px4Lite_Result_t Px4Lite_RpiMavlinkCopyRxFrame(Px4Lite_CommRxFrame_t *out);

/**
 * @brief 获取树莓派 MAVLink 物理串口当前实际波特率。
 * @param[out] baud_bps 输出波特率，单位 bit/s。
 * @return Framework 通用返回码。
 */
Px4Lite_Result_t Px4Lite_RpiMavlinkGetBaudRate(uint32_t *baud_bps);

/**
 * @brief 同步切换树莓派 MAVLink 物理串口波特率。
 * @param[in] baud_bps 目标波特率，单位 bit/s。
 * @return Framework 通用返回码。
 * @note 调用后会清空平台 MAVLink 半帧解析状态；白名单与协议时序由 Framework 管理。
 */
Px4Lite_Result_t Px4Lite_RpiMavlinkSetBaudRate(uint32_t baud_bps);

/**
 * @brief 获取 LoRa 模块当前公开状态。
 *
 * @param[in] now_ms 当前系统毫秒时间，用于超时判断。
 *
 * @return LoRa 模块状态。
 */
Px4Lite_State_t Px4Lite_LoRaGetState(uint32_t now_ms);

/**
 * @brief 查询本机 LoRa 硬件是否存在。
 *
 * @return 1 表示存在，0 表示尚未初始化或疑似不可用。
 */
uint8_t Px4Lite_LoRaIsPresent(void);

/**
 * @brief 复制 LoRa/MAVLink 通信统计。
 *
 * @param[out] out 输出缓冲区，不能为 NULL。
 *
 * @note 本函数不访问慢速总线，不阻塞。
 */
void Px4Lite_LoRaGetDebugInfo(Px4Lite_CommDebugInfo_t *out);

/**
 * @brief 复制最近一帧 LoRa/MAVLink 接收数据。
 * @param[out] out 输出缓冲区，不能为 NULL。
 * @return 复制结果。
 * @note 本接口只暴露协议帧事实，后续外设状态和值应在上层按 msg_id/sysid 解码。
 */
Px4Lite_Result_t Px4Lite_LoRaCopyRxFrame(Px4Lite_CommRxFrame_t *out);

/**
 * @brief 请求 GNSS 在所属 service 中重新初始化。
 *
 * @note recovery 回调只能置位请求标志，不能在 Health task 中执行总线 I/O。
 */
void Px4Lite_GnssRequestReinit(void);

/**
 * @brief 请求 IMU 在所属 service 中重新初始化。
 */
void Px4Lite_ImuRequestReinit(void);

/**
 * @brief 请求气压计在所属 service 中重新初始化。
 */
void Px4Lite_BaroRequestReinit(void);

/**
 * @brief 请求电源检测模块在所属 service 中重新初始化。
 */
void Px4Lite_BatteryRequestReinit(void);

/**
 * @brief 请求 LoRa 在所属 service 中重新初始化。
 */
void Px4Lite_LoRaRequestReinit(void);

/** @brief E22 配置事实；数值结果与驱动协议结果隔离在适配层。 */
typedef struct {
  uint32_t generation; /**< 事务完成序号。 */
  uint32_t request_id; /**< 当前寄存器事务号。 */
  uint32_t completed_request_id; /**< 最近结束事务号，包括中止。 */
  uint8_t completed_result; /**< 完成结果，与 result 使用相同取值。 */
  uint8_t completed_write; /**< 最近完成的是显式 CH 写请求。 */
  uint8_t completed_channel; /**< 最近完成写请求的目标 CH。 */
  uint32_t uart_done; /**< 本次上电 UART TC 次数，包括基础/实验/配置命令。 */
  uint32_t module_idle; /**< 本机 AUX 空闲帧数。 */
  uint8_t busy; /**< 配置忙标志。 */
  uint8_t ready; /**< 课堂基础参数和正常模式已确认，发射还须核对功率。 */
  uint8_t channel_known; /**< 信道及其余实际参数读回有效标志。 */
  uint8_t channel; /**< 实际 CH，0..83。 */
  uint32_t center_khz; /**< 信道中心频率，kHz。 */
  uint32_t uart_baud; /**< 模块正常模式串口速率，bit/s。 */
  uint32_t air_bps; /**< 实际空中速率，bit/s。 */
  uint16_t radio_address; /**< 模块地址，区别于 MAVLink Node ID。 */
  uint8_t net_id; /**< 无线网络 ID，0..255。 */
  uint8_t uart_format; /**< 0 为 8N1，1 为 8O1，2 为 8E1。 */
  uint8_t packet_bytes; /**< 串口分包长度，字节。 */
  uint8_t tx_power_dbm; /**< 模块发射功率档位，dBm。 */
  uint8_t fixed_transmission; /**< 1 为定点传输，0 为透明传输。 */
  uint8_t fixed_verified; /**< 仅本次硬件会话通过专项配置独立核验时有效。 */
  uint8_t lbt_enabled; /**< 实际读回的发送前监听开关。 */
  uint8_t test_profile; /**< 专项预设编号，仅在 fixed_verified 有效时解释。 */
  uint8_t result; /**< 0 未知、1 忙、2 就绪、3 配置不匹配、4 超时、5 I/O、6 验证失败。 */
} Px4Lite_LoRaConfig_t;
/** @brief 只复制已发布配置与传输事实。 */
void Px4Lite_LoRaCopyConfig(Px4Lite_LoRaConfig_t *out);
/** @brief 临时切换专项预设或恢复透明配置。只由 CommTask 发起。 */
Px4Lite_Result_t Px4Lite_LoRaTestProfile(uint8_t fixed, uint8_t profile, uint32_t now_ms);
/** @brief 只撤销尚未交给DMA的无线数据帧，保留配置命令和在途DMA。 */
void Px4Lite_LoRaCancelPendingTx(void);
/** @brief 普通无线帧是否已完成本机发送收尾，不受功率准入或静默开关影响。 */
uint8_t Px4Lite_LoRaTxDrained(void);
/** @brief CommTask 请求仅修改信道。 */
Px4Lite_Result_t Px4Lite_LoRaApplyChannel(uint8_t channel,uint32_t now_ms);
/** @brief 配置区原始读取；只供 Framework 配置服务使用。 */
Px4Lite_Result_t Px4Lite_ConfigStoreRead(uint32_t offset, uint8_t *out, uint16_t length);
/** @brief 单字追加编程，BUSY 表示硬件操作已发起。 */
Px4Lite_Result_t Px4Lite_ConfigStoreProgramWord(uint32_t offset, uint32_t value);
/** @brief 收取编程结果并锁定 Flash 控制器。 */
Px4Lite_Result_t Px4Lite_ConfigStoreFinishWord(void);
#endif
