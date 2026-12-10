/** @file display.h @brief Display 层业务门面；消费者通过此接口读取状态和驱动显示，不访问 LVGL/BSP。 */
#ifndef DISPLAY_H
#define DISPLAY_H

#include <stdint.h>
#include "px4lite_attitude.h"
#include "px4lite_control.h"

/** @brief 本机供电文字隐藏上限，单位mV；不大于此值时V/A/W显示N/A，不改变采样事实。 */
#ifndef DISPLAY_SUPPLY_HIDE_AT_OR_BELOW_MV
#define DISPLAY_SUPPLY_HIDE_AT_OR_BELOW_MV 5000U
#endif

/**
 * @brief 纯显示策略：有效供电电压高于隐藏上限时才展示本机供电文字。
 * @param[in] voltage_mv 未经屏幕取整的有效电压，单位mV；有效位由调用者独立判断。
 * @return 大于上限返回1，否则返回0；不代表电流计在位、硬件状态或控制许可。
 */
static inline uint8_t Display_SupplyVoltageVisible(uint32_t voltage_mv)
{
  return (voltage_mv > DISPLAY_SUPPLY_HIDE_AT_OR_BELOW_MV) ? 1U : 0U;
}

/** @brief SD 自检灯只表示存储可用性，返回 HMI 编码 2（绿）或 3（红）。 */
static inline uint16_t Display_MapStorageStateValue(Px4Lite_State_t state)
{
  return (state == PX4LITE_STATE_ONLINE) ? 2U : 3U;
}

/** @brief 显示任务内使用的运行状态；LCD 与触摸独立就绪。 */
typedef struct {
  uint8_t display_ready; /**< LCD/LVGL 已就绪。 */
  uint8_t touch_registered; /**< LVGL 输入设备已在启动时注册。 */
  uint8_t touch_ready; /**< 触摸控制器已就绪。 */
  uint8_t touch_recovering; /**< 触摸正在初始化或等待重试。 */
  uint8_t touch_last_error; /**< 最近触摸错误，恢复成功清零。 */
  uint32_t touch_recovery_count; /**< 初始化尝试次数，含首次启动。 */
} Display_RuntimeStatus_t;
/** @brief 同一显示任务复制运行状态，无 I/O，无动态内存操作。 */
void Display_GetRuntimeStatus(Display_RuntimeStatus_t *out);

typedef enum {
  DISPLAY_OK = 0,    /* 显示模块正常 */
  DISPLAY_NOT_READY, /* HMI 或显示链路未就绪 */
  DISPLAY_ERROR      /* 显示模块发生错误 */
} Display_Result_t;

typedef enum {
  DISPLAY_HMI_ACCESS_RO = 0, /* HMI 只读变量，由主控刷新到屏幕*/
  DISPLAY_HMI_ACCESS_RW      /* HMI 可写变量，作为参数或命令入口 */
} Display_HmiAccess_t;

typedef enum {
  DISPLAY_HMI_TYPE_U16 = 0, /* 16 位无符号变量 */
  DISPLAY_HMI_TYPE_I16,     /* 16 位有符号变量 */
  DISPLAY_HMI_TYPE_U32,     /* 32 位无符号变量 */
  DISPLAY_HMI_TYPE_I32      /* 32 位有符号变量 */
} Display_HmiDataType_t;

typedef enum {
  DISPLAY_HMI_PAGE_LOGO = 0,   /* 已废弃：开机 Logo 页已移除，保留枚举值以维持路由 ID 稳定 */
  DISPLAY_HMI_PAGE_SELF_CHECK, /* 上电首页/自检页：进度、模块状态和故障码 */
  DISPLAY_HMI_PAGE_FLIGHT,     /* 飞行数据页：系统栏、时间/电源/温湿度气压、消息日志*/
  DISPLAY_HMI_PAGE_AIRCRAFT,   /* 飞机情况页：系统栏、姿态/LoRa 通信、消息日志*/
  DISPLAY_HMI_PAGE_DATA,       /* 定位数据页：系统、GNSS 定位、消息日志*/
  DISPLAY_HMI_PAGE_MOTOR,      /* 电机控制页：四路油门滑条和急停入口 */
  DISPLAY_HMI_PAGE_ALARM,      /* 告警页：运行期告警码和原因表*/
  DISPLAY_HMI_PAGE_HIDDEN,     /* 通信工作区；保留历史 ID，可由头部入口或 KEY0 打开。 */
  DISPLAY_HMI_PAGE_DIAGNOSTICS, /**< 自检二级诊断：模块、故障与运行状态。 */
  DISPLAY_HMI_PAGE_EVENT_HISTORY, /**< 保留原事件历史页编号，精简固件拒绝切入。 */
  DISPLAY_HMI_PAGE_DETAILS, /**< 二级测量详情和有界逐路步进。 */
  DISPLAY_HMI_PAGE_INSPECTOR, /**< 通信二级观察；Messages/Raw/Decoded同级。 */
  DISPLAY_HMI_PAGE_NMEA, /**< 与MAVLink互斥的原始定位观察。 */
  DISPLAY_HMI_PAGE_SERIAL, /**< H1/B1本机响应事实。 */
  DISPLAY_HMI_PAGE_OBSERVE, /**< 两路共享观察/统计和局部定位漂移。 */
  DISPLAY_HMI_PAGE_RECORD, /**< 手动CSV及本次写入/同步结果。 */
  DISPLAY_HMI_PAGE_BARO, /**< 气压计、温度及状态。 */
  DISPLAY_HMI_PAGE_REMOTE_ID, /**< Remote ID 本机 UART4 发送状态。 */
  DISPLAY_HMI_PAGE_ATTITUDE_SIM, /**< 本机单轴姿态仿真。 */
  DISPLAY_HMI_PAGE_ESC_CAL, /**< 本机有线 PWM 电调手动校准页。 */
  DISPLAY_HMI_PAGE_COUNT       /* 页面数量 */
} Display_HmiPage_t;

#define DISPLAY_MOTOR_TRACK_W       30U
#define DISPLAY_MOTOR_TRACK_H       166U
#define DISPLAY_MOTOR_TRACK_TOP_Y   144U
#define DISPLAY_MOTOR_TRACK1_X      270U
#define DISPLAY_MOTOR_TRACK2_X      355U
#define DISPLAY_MOTOR_TRACK3_X      440U
#define DISPLAY_MOTOR_TRACK4_X      525U
#define DISPLAY_MOTOR_HANDLE_HALF_W 22U
#define DISPLAY_MOTOR_HANDLE_HALF_H 7U
#define DISPLAY_MOTOR_ESTOP_X       250U
#define DISPLAY_MOTOR_ESTOP_Y       344U
#define DISPLAY_MOTOR_ESTOP_W       328U
#define DISPLAY_MOTOR_ESTOP_H       52U

typedef enum {
  DISPLAY_HMI_VAR_SELF_CHECK_5GA = 0,    /* 5G-A 通信模块自检状态*/
  DISPLAY_HMI_VAR_SELF_CHECK_MPU6050,    /* MPU6050 姿态传感器自检状态*/
  DISPLAY_HMI_VAR_SELF_CHECK_BME280,     /* BME280 环境传感器自检状态*/
  DISPLAY_HMI_VAR_SELF_CHECK_SD,         /* SD 卡存储自检状态*/
  DISPLAY_HMI_VAR_SELF_CHECK_MOTOR,      /* 电机 1 驱动自检状态*/
  DISPLAY_HMI_VAR_SELF_CHECK_MOTOR_2,    /* 电机 2 驱动自检状态*/
  DISPLAY_HMI_VAR_SELF_CHECK_MOTOR_3,    /* 电机 3 驱动自检状态*/
  DISPLAY_HMI_VAR_SELF_CHECK_MOTOR_4,    /* 电机 4 驱动自检状态*/
  DISPLAY_HMI_VAR_SELF_CHECK_POWER,      /* 电源采样自检状态*/
  DISPLAY_HMI_VAR_SELF_CHECK_BUZZER,     /* 蜂鸣器自检状态*/
  DISPLAY_HMI_VAR_SELF_CHECK_KEY,        /* 按键自检状态*/
  DISPLAY_HMI_VAR_SELF_CHECK_DEBUG,      /* 调试接口自检状态*/
  DISPLAY_HMI_VAR_SELF_CHECK_GNSS,       /* GNSS 自检状态*/
  DISPLAY_HMI_VAR_SELF_CHECK_LORA,       /* LoRa 自检状态*/
  DISPLAY_HMI_VAR_SELF_CHECK_REMOTEID,   /* RemoteID(UART4→ESP32-S3)本地发送通道自检状态*/
  DISPLAY_HMI_VAR_SELF_CHECK_ERROR_CODE, /* 上电自检故障码*/
  DISPLAY_HMI_VAR_DATA_SELFCHECK_RESULT, /* 自检结果位图 (uint32) */
  DISPLAY_HMI_VAR_SYSTEM_STATUS,         /* 系统总状态，来源 CNS_State.system */
  DISPLAY_HMI_VAR_UPTIME_MS,             /* 系统运行时间，单位 ms */
  DISPLAY_HMI_VAR_BATTERY_VOLTAGE,       /* 主控电池电压(ADC1)，单位 0.01V */
  DISPLAY_HMI_VAR_BATTERY_CURRENT,       /* 主控电流(ADC)，单位 0.1A */
  DISPLAY_HMI_VAR_BATTERY_PERCENT,       /* 主控电池电量(ADC1)，单位 % */
  DISPLAY_HMI_VAR_MOTOR_BAT_VOLTAGE,     /* 电机电池电压(ADC2)，单位 0.01V */
  DISPLAY_HMI_VAR_MOTOR_BAT_CURRENT,     /* 电机电流(ADC)，单位 0.1A */
  DISPLAY_HMI_VAR_MOTOR_BAT_PERCENT,     /* 电机电池电量(ADC2)，单位 % */
  DISPLAY_HMI_VAR_GNSS_FIX,              /* GNSS 信号状态：0=断开，非0=正常 */
  DISPLAY_HMI_VAR_GNSS_SAT_COUNT,        /* GNSS 使用卫星数量 */
  DISPLAY_HMI_VAR_GNSS_HDOP,             /* GNSS HDOP，单位 0.01 */
  DISPLAY_HMI_VAR_LATITUDE,              /* 纬度，单位 1e-7 度*/
  DISPLAY_HMI_VAR_LONGITUDE,             /* 经度，单位 1e-7 度*/
  DISPLAY_HMI_VAR_ALTITUDE,              /* 高度，单位 mm */
  DISPLAY_HMI_VAR_GNSS_SPEED,            /* GNSS 地速，单位 0.01m/s */
  DISPLAY_HMI_VAR_GNSS_TIME,             /* 本地显示时间，格式 HHMMSS */
  DISPLAY_HMI_VAR_ROLL,                  /* 横滚角，单位 0.1 度*/
  DISPLAY_HMI_VAR_PITCH,                 /* 俯仰角，单位 0.1 度*/
  DISPLAY_HMI_VAR_YAW,                   /* 偏航角，单位 0.1 度*/
  DISPLAY_HMI_VAR_TEMPERATURE,           /* 温度，单位 0.1 摄氏度*/
  DISPLAY_HMI_VAR_HUMIDITY,              /* 湿度，单位 0.1%RH */
  DISPLAY_HMI_VAR_PRESSURE,              /* 气压，单位 Pa */
  DISPLAY_HMI_VAR_LORA_STATUS,           /* LoRa 在线或链路状态*/
  DISPLAY_HMI_VAR_LORA_TX_COUNT,         /* LoRa 发送计数*/
  DISPLAY_HMI_VAR_LORA_RX_COUNT,         /* LoRa 接收计数 */
  DISPLAY_HMI_VAR_LORA_HEARTBEAT,        /* LoRa 心跳状态*/
  DISPLAY_HMI_VAR_LORA_ACK_COUNT,        /* LoRa ACK 计数 */
  DISPLAY_HMI_VAR_LORA_LOSS_RATE,        /* LoRa 丢包率，单位 0.1% */
  DISPLAY_HMI_VAR_ALARM_CODE,            /* 当前告警码*/
  DISPLAY_HMI_VAR_MOTOR_PWM_1,           /* 电机 1 PWM 命令入口，单位 % */
  DISPLAY_HMI_VAR_MOTOR_PWM_2,           /* 电机 2 PWM 命令入口，单位 % */
  DISPLAY_HMI_VAR_MOTOR_PWM_3,           /* 电机 3 PWM 命令入口，单位 % */
  DISPLAY_HMI_VAR_MOTOR_PWM_4,           /* 电机 4 PWM 命令入口，单位 % */
  DISPLAY_HMI_VAR_ALARM_ACTIVE_MASK,     /* 当前激活告警位图*/
  DISPLAY_HMI_VAR_ALARM_ROW1_CODE,       /* 告警表第 1 行告警码 */
  DISPLAY_HMI_VAR_ALARM_ROW2_CODE,       /* 告警表第 2 行告警码 */
  DISPLAY_HMI_VAR_ALARM_ROW3_CODE,       /* 告警表第 3 行告警码 */
  DISPLAY_HMI_VAR_ALARM_ROW4_CODE,       /* 告警表第 4 行告警码 */
  DISPLAY_HMI_VAR_ALARM_ROW5_CODE,       /* 告警表第 5 行告警码 */
  DISPLAY_HMI_VAR_CLOCK_TIME,            /* 本地显示时间，编码 HHMMSS，由业务层喂值*/
  DISPLAY_HMI_VAR_DATE,                  /* 本地显示日期，编码 YYYYMMDD，由业务层喂值*/
  DISPLAY_HMI_VAR_FLIGHT_TIME_S,         /* 飞行时间(上电后运行)，单位 s */
  DISPLAY_HMI_VAR_MESSAGE_LOG,           /* 保留原消息日志变量编号 */
  DISPLAY_HMI_VAR_VIEW_NODE_ID,          /* 当前查看对象编号：本地=本机sysid(UID派生)，远端=选中节点，显示 DCDW-xxx */
  DISPLAY_HMI_VAR_MOTOR_TARGET_1,        /* 电机1学生设定目标，单位% */
  DISPLAY_HMI_VAR_MOTOR_TARGET_2,        /* 电机2学生设定目标，单位% */
  DISPLAY_HMI_VAR_MOTOR_TARGET_3,        /* 电机3学生设定目标，单位% */
  DISPLAY_HMI_VAR_MOTOR_TARGET_4,        /* 电机4学生设定目标，单位% */
  DISPLAY_HMI_VAR_MOTOR_CONTROL_MODE,    /* 0=直控，1=姿态辅助，2=远端未上报 */
  DISPLAY_HMI_VAR_MOTOR_OPERATION_STATE, /* Px4Lite_MotorOperationState_t；255=远端未上报 */
  DISPLAY_HMI_VAR_ATTITUDE_ACTION,       /* Px4Lite_AttitudeAction_t */
  DISPLAY_HMI_VAR_ATTITUDE_PHASE,        /* Px4Lite_AttitudePhase_t */
  DISPLAY_HMI_VAR_ATTITUDE_REASON,       /* Px4Lite_AttitudeReason_t */
  DISPLAY_HMI_VAR_ATTITUDE_PROGRESS,     /* 校准进度，0到100 */
  DISPLAY_HMI_VAR_ATTITUDE_REFERENCE,    /* 本机显示相对基准是否启用 */
  DISPLAY_HMI_VAR_INPUT_POWER_MW,       /**< 已启用总输入的功率，单位 mW；仅电压/电流均有效时可用。 */
  DISPLAY_HMI_VAR_MOTOR_LOCKED,         /**< 本机人工锁实际状态，0解锁、1上锁；未知时该变量无效。 */
  DISPLAY_HMI_VAR_COUNT                  /* HMI 变量数量 */
} Display_HmiVariableId_t;

typedef struct {
  Display_HmiPage_t page; /* Display 内部页面枚举 */
  uint16_t page_id;       /* 固件内部页面 ID */
  const char *name;       /* 页面名称，供调试和文档生成使用*/
  uint16_t refresh_ms;    /* 页面默认刷新周期，0 表示不周期刷新*/
} Display_HmiPageConfig_t;

typedef struct {
  Display_HmiVariableId_t id;      /* Display 内部变量 ID */
  Display_HmiPage_t page;          /* 变量所属页面*/
  uint16_t var_addr;               /* ATK-MD0700 虚拟变量地址，不是屏幕硬件地址 */
  Display_HmiDataType_t data_type; /* 变量数据类型 */
  Display_HmiAccess_t access;      /* 变量读写属性*/
  uint16_t refresh_ms;             /* 变量刷新周期，0 表示事件触发 */
  uint16_t x;                      /* 横屏显示区域左上角 X */
  uint16_t y;                      /* 横屏显示区域左上角 Y */
  uint16_t width;                  /* 横屏显示区域宽度 */
  uint16_t height;                 /* 横屏显示区域高度 */
  const char *name;                /* 变量名称，需要和 ATK-MD0700 模拟字段表一致*/
  const char *unit;                /* 显示单位或比例系数说明*/
  const char *source;              /* 数据来源或命令入口说明*/
} Display_HmiVariableConfig_t;

typedef struct {
  Display_HmiPage_t page;     /* 触摸区域所属页面*/
  Display_HmiVariableId_t id; /* 命中的变量 ID */
  uint16_t var_addr;          /* 命中的虚拟变量地址 */
  uint16_t x1;                /* 触摸区域左上角 X */
  uint16_t y1;                /* 触摸区域左上角 Y */
  uint16_t x2;                /* 触摸区域右下角 X */
  uint16_t y2;                /* 触摸区域右下角 Y */
  int16_t delta;              /* 相对增量，非绝对写入时使用*/
  uint16_t absolute_value;    /* 绝对写入值*/
  uint8_t set_absolute;       /* 0 表示按相对增量调整，1 表示写入绝对值*/
  const char *name;           /* 触摸区域名称 */
} Display_HmiTouchRegionConfig_t;

/**
 * @brief       设置 uint16 显示变量缓存
 * @param       id: 显示变量 ID
 * @param       value: 写入的 16 位无符号值
 * @retval      Display_Result_t: 设置结果
 */
Display_Result_t Display_SetHmiValueU16(Display_HmiVariableId_t id, uint16_t value);

/**
 * @brief       设置 int16 显示变量缓存
 * @param       id: 显示变量 ID
 * @param       value: 写入的 16 位有符号值
 * @retval      Display_Result_t: 设置结果
 */
Display_Result_t Display_SetHmiValueI16(Display_HmiVariableId_t id, int16_t value);

/**
 * @brief       设置 uint32 显示变量缓存
 * @param       id: 显示变量 ID
 * @param       value: 写入的 32 位无符号值
 * @retval      Display_Result_t: 设置结果
 */
Display_Result_t Display_SetHmiValueU32(Display_HmiVariableId_t id, uint32_t value);

/**
 * @brief       设置 int32 显示变量缓存
 * @param       id: 显示变量 ID
 * @param       value: 写入的 32 位有符号值
 * @retval      Display_Result_t: 设置结果
 */
Display_Result_t Display_SetHmiValueI32(Display_HmiVariableId_t id, int32_t value);

/**
 * @brief       读取当前显示变量缓存原始值
 * @param       id: 显示变量 ID
 * @param       value: 原始值输出指针
 * @retval      Display_Result_t: 读取结果
 */
Display_Result_t Display_GetHmiRawValue(Display_HmiVariableId_t id, uint32_t *value);

/**
 * @brief       请求读取显示变量
 * @param       id: 显示变量 ID
 * @retval      Display_Result_t: 请求结果
 */
Display_Result_t Display_RequestHmiRead(Display_HmiVariableId_t id);

/**
 * @brief       初始化 Display 层元数据和 ATK-MD0700 显示骨架
 * @param       无
 * @retval      Display_Result_t: 初始化结果
 */
Display_Result_t Display_Init(void);

/**
 * @brief       显示模块自检
 * @param       error_code: 错误码输出指针，可传入空指针
 * @retval      Display_Result_t: 自检结果
 */
Display_Result_t Display_SelfCheck(uint16_t *error_code);

/**
 * @brief Request display hardware reinitialization from the display owner task.
 */
void Display_RequestRecover(void);

/**
 * @brief       周期刷新当前显示页面
 * @param       now_ms: 当前系统时间，单位 ms
 * @retval      Display_Result_t: 刷新结果
 */
/**
 * @brief       从应用只读快照准备一版完整显示缓存
 * @param       now_ms: 当前系统时间，单位 ms
 * @retval      Display_Result_t: 准备结果
 */
Display_Result_t Display_PrepareSnapshot(uint32_t now_ms);

/**
 * @brief       执行一次有预算约束的显示刷新步骤
 * @param       now_ms: 当前系统时间，单位 ms
 * @param       budget_us: 本次刷新预算，单位 us
 * @retval      Display_Result_t: 刷新结果；仍有工作时返回 DISPLAY_NOT_READY
 */
Display_Result_t Display_RefreshStep(uint32_t now_ms, uint32_t budget_us);

/**
 * @brief       切换当前显示页面
 * @param       page: 目标页面 ID
 * @retval      Display_Result_t: 切换结果
 */
Display_Result_t Display_SetHmiPage(Display_HmiPage_t page);

/**
 * @brief       获取当前显示页面
 * @param       无
 * @retval      Display_HmiPage_t: 当前页面 ID
 */
Display_HmiPage_t Display_GetCurrentHmiPage(void);

/**
 * @brief       查询是否有页面请求、未完成的布局、文字更新或脏区
 * @param       无
 * @retval      uint8_t: 非 0 表示需要尽快重绘当前页
 * @note        供显示任务在常规刷新周期之外立即触发一次刷新，缩短切页延迟
 */
uint8_t Display_HasPendingRedraw(void);

/**
 * @brief       轮询触摸输入并处理页面导航或变量写入
 * @param       无
 * @retval      Display_Result_t: 处理结果
 */
Display_Result_t Display_PollTouch(void);

/**
 * @brief       轮询 KEY0 按键，按下边沿切换隐藏页
 * @param       无
 * @retval      Display_Result_t: 处理结果
 * @note        非隐藏页按下时记忆当前页并弹出隐藏页，隐藏页按下时返回原页面
 */
Display_Result_t Display_PollKey(void);

/**
 * @brief       在屏幕底部显示启动阶段码
 * @param       code: 阶段码
 * @retval      无
 */
void Display_ShowBootCode(uint8_t code);

/**
 * @brief       处理 ATK-MD0700 触摸坐标
 * @param       x: 触摸。X 坐标
 * @param       y: 触摸。Y 坐标
 * @param       id: 命中的显示变量 ID 输出指针，可传入空指针
 * @param       value: 更新后的变量值输出指针，可传入空指针
 * @retval      Display_Result_t: 处理结果
 */
Display_Result_t Display_HandleTouch(uint16_t x, uint16_t y, Display_HmiVariableId_t *id, uint32_t *value);

Display_Result_t Display_RequestMotorThrottle(Display_HmiVariableId_t id, uint16_t throttle_percent);

Display_Result_t Display_RequestMotorAutoTakeoff(void);

Display_Result_t Display_RequestMotorEmergencyStop(void);

/**
 * @brief 请求本机人工上锁或解锁，动作结果与锁状态均以App控制接口为准。
 * @param[in] locked 1上锁并撤收、0仅允许后续控制；解锁不提交油门。
 * @return DISPLAY_OK表示请求执行成功，NOT_READY表示本机控制未就绪，ERROR表示拒绝或执行失败。
 */
Display_Result_t Display_RequestMotorLocked(uint8_t locked);

/** @brief 确认触屏按下时读取的急停序号后解锁。 */
Display_Result_t Display_RequestMotorUnlock(uint32_t stop_sequence);

Display_Result_t Display_RequestMotorAutoLanding(void);

/** @brief 本机选择直控/姿态辅助；远端显示时拒绝。 */
Display_Result_t Display_RequestMotorControlMode(Px4Lite_ControlMode_t mode);

/** @brief 请求传感器零偏校准、设置显示零位或恢复基准。 */
Display_Result_t Display_RequestAttitudeAction(Px4Lite_AttitudeAction_t action);

Display_Result_t Display_RequestAttitudeLevelCalibration(void);

/**
 * @brief       获取页面配置表数量
 * @param       无
 * @retval      uint16_t: 页面数量
 */
uint16_t Display_GetHmiPageCount(void);

/**
 * @brief       获取页面配置项
 * @param       无
 * @retval      const Display_HmiPageConfig_t *: 页面配置表指针
 */
const Display_HmiPageConfig_t *Display_GetHmiPageTable(void);

/**
 * @brief       获取显示变量配置表数量
 * @param       无
 * @retval      uint16_t: 显示变量数量
 */
uint16_t Display_GetHmiVariableCount(void);

/**
 * @brief       获取显示变量配置项
 * @param       无
 * @retval      const Display_HmiVariableConfig_t *: 显示变量配置表指针
 */
const Display_HmiVariableConfig_t *Display_GetHmiVariableTable(void);

/**
 * @brief       获取触摸区域配置表数量
 * @param       无
 * @retval      uint16_t: 触摸区域数量
 */
uint16_t Display_GetHmiTouchRegionCount(void);

/**
 * @brief       获取触摸区域配置项
 * @param       无
 * @retval      const Display_HmiTouchRegionConfig_t *: 触摸区域配置表指针
 */
const Display_HmiTouchRegionConfig_t *Display_GetHmiTouchRegionTable(void);

#endif
