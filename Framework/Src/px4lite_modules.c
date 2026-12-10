/**
 * @file px4lite_modules.c
 * @brief Framework 测量发布、导航转换、通信调度和健康状态实现。
 *
 * @details
 * 本文件承载 sensor、estimator、comm 和 health 周期任务的核心服务。普通传感器
 * 统一由 sensor 任务采集；Health task 独占 OFFLINE/FAILED 判定；状态复制通过
 * 版本号保持一致性。连接声光仅观察既有一致快照并排队，不新增外设I/O或改写状态策略。
 */

#include "px4lite_modules.h"
#include "px4lite_alarm.h"
#include "px4lite_attitude.h"
#include "px4lite_bmi088_uplink.h"
#include "px4lite_config.h"
#include "px4lite_control.h"
#include "px4lite_faults.h"
#include "px4lite_platform.h"
#include "px4lite_recovery.h"
#include "px4lite_time.h"
#include "px4lite_topics.h"
#include "px4lite_runtime_stats.h"
#include "px4lite_diagnostic_capture.h"
#include "px4lite_mavlink_rx.h"
#include "px4lite_mavlink_tx.h"
#include "px4lite_gnss_raw_uplink.h"
#include "px4lite_gnss_uplink.h"
#include "px4lite_lora_lab.h"
#include "px4lite_remote_telemetry.h"
#include "px4lite_remoteid_tx.h"
#include "px4lite_startup_tone.h"
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>
#include <string.h>

static Px4Lite_ModuleStatus_t s_status[PX4LITE_MODULE_COUNT];
static Px4Lite_DrivePowerSample_t s_drive_power_sample;

/** @brief 复制最近的动力输入结果。 */
void Px4Lite_CopyDrivePowerSample(Px4Lite_DrivePowerSample_t *out)
{
  taskENTER_CRITICAL();
  *out = s_drive_power_sample;
  taskEXIT_CRITICAL();
}
static uint32_t s_status_version;
#define MODULE_BIT(id) (1UL << (id))
#define MODULE_EXPERIMENT_MASK (MODULE_BIT(PX4LITE_MODULE_GNSS) | MODULE_BIT(PX4LITE_MODULE_IMU) | \
                                MODULE_BIT(PX4LITE_MODULE_BARO) | MODULE_BIT(PX4LITE_MODULE_LORA) | \
                                MODULE_BIT(PX4LITE_MODULE_REMOTE_ID))
static Px4Lite_ModuleExperimentDisplay_t s_experiment_display;
static uint32_t s_experiment_pending; /**< 临界区保护的 owner 待执行切换位图。 */
static uint32_t s_experiment_local_open; /**< 临界区保护的本地开启请求，每个模块占一位。 */
static uint32_t s_experiment_restarted; /**< 本次启动中曾恢复服务，用于选择重新开启的超时起点。 */
static uint8_t s_experiment_imu_reset; /**< estimator 下一轮撤销停采前的估计值。 */
static uint32_t s_gnss_sequence;
#if PX4LITE_ENABLE_GNSS
/** @brief sensor提供本次启用的串口活动，Health只读，受模块状态临界区保护。 */
static struct {
  uint32_t last_byte_ms; /**< 最近任意串口字节时刻，不能替代合法帧。 */
  uint8_t byte_seen;     /**< 时间戳有效，0ms也允许。 */
  uint8_t fast;          /**< 最近合法帧携带的实测快档标志。 */
} s_gnss_link;
#endif
static uint32_t s_imu_sequence;
static uint32_t s_baro_sequence;
#if PX4LITE_ENABLE_BATTERY
/** @brief 电源采样服务内部事实；下标 0/1 保留两组既有数据身份，只由 sensor 写入。 */
typedef struct {
  uint32_t sequence;       /**< 本组发布序号，0 表示尚未发布。 */
  uint32_t last_work_ms;   /**< 最近一次正常采样启动时刻，单位ms；BUSY恢复轮询不推迟1Hz锚点。 */
  uint32_t sample_time_ms; /**< 最近有效电压采样时间，单位 ms；0 是合法启动时刻。 */
  uint8_t work_started;   /**< 1 表示已执行首次采集，避免以零毫秒充当未开始。 */
  uint8_t sample_seen;    /**< 1 表示本组曾产生有效电压快照。 */
  uint8_t io_failed;      /**< 1 表示最近一次采集存在电压或电流 I/O 失败。 */
  uint8_t low_voltage;    /**< 最近电压告警事实，1 表示低压。 */
  uint8_t retry_pending;  /**< 仅第二组电压恢复采样未完成为1，下一sensor周期继续，不改变普通1Hz。 */
} Px4Lite_PowerChannelFact_t;
static Px4Lite_PowerChannelFact_t s_power_facts[2];
#endif
static uint32_t s_navigation_sequence;
static int32_t s_navigation_attitude_cache[6]; /**< 最近姿态/角速度，单位0.01度/0.01度每秒；仅估计任务写。 */
static uint8_t s_navigation_last_fix; /**< 上次发布的本机定位等级，维度单独到期时也发布变化。 */
static uint32_t s_navigation_last_valid_mask; /**< 上次发布字段位，断流过期时也必须发布撤销。 */
static uint32_t s_health_sequence;
static uint32_t s_start_ms;
static volatile uint8_t s_remoteid_reinit_requested;
#if PX4LITE_ENABLE_REMOTE_ID
static uint8_t s_remoteid_present_prev; /**< PC8 上一拍在位状态，0xFF 为首拍未知，用于热插拔边沿。 */
#endif
#if PX4LITE_ENABLE_LORA
static uint8_t s_lora_link_reset_pending; /**< 1 表示链路已复位且等待重新可用，避免每周期重复复位。 */
#endif
#if PX4LITE_ENABLE_IMU
/** @brief 采集任务独占，供现场调试器和映射文件核对读数延迟及空读。 */
static volatile struct {
  uint32_t last_attempt_ms; /**< 最近一次读请求的任务时刻。 */
  uint32_t longest_interval_ms; /**< 两次尝试的最长间隔。 */
  uint32_t delayed_attempts; /**< 两次尝试相隔至少两个计划节拍的次数。 */
  uint32_t no_sample; /**< 适配器未交付新样本的次数，含启动门控。 */
  uint8_t started; /**< 区分尚未读与 0 ms 时刻。 */
} s_imu_read_timing;
#endif
static uint32_t s_last_baro_work_ms;
static uint8_t s_baro_work_started; /**< 是否已发出首个气压测量许可，避免 0 ms 哨兵冲突。 */
static Px4Lite_AttitudeState_t s_attitude_state;
static uint8_t s_attitude_action_request; /**< 临界区保护的单槽请求；估计任务唯一消费者。 */
static Px4Lite_AttitudeStatus_t s_attitude_status; /**< 临界区发布的操作快照。 */
static Px4Lite_ImuLabState_t s_lab_measurement; /**< 估计任务唯一写入，按需旁路统计，无额外 FIFO。 */
static Px4Lite_ImuLabRequest_t s_lab_command; /**< 显示任务发出的单槽请求。 */
static uint32_t s_lab_command_ms; /**< 请求时刻，避免计入延迟处理期间的旧样本。 */
static uint32_t s_lab_seen_ms; /**< 最后一次读取时间，停止查看时关闭闲置教学计算。 */
static uint8_t s_lab_pending, s_lab_writing, s_lab_visible; /**< 排队、写入中、近期有读者。 */
/** @brief 一次估计周期的旁路处理策略，手动停止以请求时刻划分同批样本。 */
typedef enum { LAB_SKIP, LAB_FEED, LAB_STOP_AT_TIME, LAB_RECORD_STOP_AT_TIME } ImuLabCycle_t;

/**
 * @brief 根据定位类型、卫星数和 HDOP 计算有限范围 GNSS 质量分。
 *
 * @param[in] gnss GNSS 测量快照，不能为 NULL。
 *
 * @return 质量分，范围 0 到 100。
 */
static uint8_t Px4Lite_GnssQuality(const Px4Lite_SensorGnss_t *gnss)
{
  uint8_t quality;

  if (gnss->fix_type == 0U) { return ((gnss->gps_visible + gnss->bds_visible) != 0U) ? 20U : 5U; }

  quality = 100U;
  if (gnss->satellites_used < 8U) { quality = (uint8_t)(quality - 20U); }
  if (gnss->hdop_x100 > 200U) {
    quality = (uint8_t)(quality - 30U);
  } else if (gnss->hdop_x100 > 100U) {
    quality = (uint8_t)(quality - 10U);
  }
  return quality;
}

/**
 * @brief 查询 Framework 模块是否被配置启用。
 *
 * @param[in] id 模块编号。
 *
 * @return 1 表示启用，0 表示关闭或模块编号非法。
 */
static uint8_t Px4Lite_IsModuleEnabled(Px4Lite_ModuleId_t id)
{
  switch (id) {
    case PX4LITE_MODULE_GNSS:
      return PX4LITE_ENABLE_GNSS;
    case PX4LITE_MODULE_IMU:
      return PX4LITE_ENABLE_IMU;
    case PX4LITE_MODULE_BARO:
      return PX4LITE_ENABLE_BARO;
    case PX4LITE_MODULE_BATTERY:
      return PX4LITE_ENABLE_BATTERY;
    case PX4LITE_MODULE_LORA:
      return PX4LITE_ENABLE_LORA;
    case PX4LITE_MODULE_5G:
      return PX4LITE_ENABLE_5G;
    case PX4LITE_MODULE_STORAGE:
      return PX4LITE_ENABLE_STORAGE;
    case PX4LITE_MODULE_REMOTE_ID:
      return PX4LITE_ENABLE_REMOTE_ID;
    case PX4LITE_MODULE_DISPLAY:
      return PX4LITE_ENABLE_DISPLAY;
    case PX4LITE_MODULE_CONTROL:
      return PX4LITE_ENABLE_CONTROL;
    case PX4LITE_MODULE_ALARM:
      return PX4LITE_ENABLE_ALARM;
    case PX4LITE_MODULE_SYSTEM:
    case PX4LITE_MODULE_ESTIMATOR:
    case PX4LITE_MODULE_BUSINESS:
      return 1U;
    default:
      return 0U;
  }
}

#if PX4LITE_ENABLE_MODULE_CONNECTION_FEEDBACK
#if (PX4LITE_MODULE_FEEDBACK_STARTUP_MS > 60000U) || \
    (PX4LITE_MODULE_FEEDBACK_STABLE_MS < PX4LITE_HEALTH_PERIOD_MS) || \
    (PX4LITE_MODULE_FEEDBACK_STABLE_MS > 10000U)
#error "Module feedback requires startup0..60000ms and stable health-period..10000ms"
#endif
/** @brief 只监测已有明确设备/服务可用性事实的六类模块，不将网络或ADC读数当物理在位。 */
static const Px4Lite_ModuleId_t s_connection_feedback_ids[] = {
  PX4LITE_MODULE_GNSS, PX4LITE_MODULE_IMU, PX4LITE_MODULE_BARO,
  PX4LITE_MODULE_LORA, PX4LITE_MODULE_REMOTE_ID, PX4LITE_MODULE_STORAGE
};
/** @brief 单模块连接边沿观察器；由Health唯一写入，所有时间均为真实毫秒。 */
typedef struct {
  uint32_t candidate_rx_ms; /**< GNSS恢复候选的首帧时刻，避免仅一条孤立应答触发恢复音。 */
  uint32_t candidate_since_ms; /**< 最近一致候选开始时刻，单位ms，允许从0开始和自然回绕。 */
  uint8_t initialized; /**< 已由明确状态建立静默基线为1。 */
  uint8_t connected; /**< 最近确认可用为1，确认不可用为0，不代表物理插拔结论。 */
  uint8_t candidate; /**< 正在等待稳定的候选，1为连接、0为中断。 */
  uint8_t candidate_pending; /**< 候选有效为1，避免以时间0作无候选哨兵。 */
} Px4Lite_ConnectionFeedback_t;
static Px4Lite_ConnectionFeedback_t s_connection_feedback[
  sizeof(s_connection_feedback_ids) / sizeof(s_connection_feedback_ids[0])];
static uint32_t s_connection_feedback_start_ms; /**< 最近一次提示基线初始化时刻，单位ms。 */
static uint8_t s_connection_feedback_startup_done; /**< 启动窗口已结束为1，避免运行49.7天后再次静默建基线。 */

/** @brief 初始化/重复初始化只重建提示基线，不制造模块离线、恢复或历史拔插事件。 */
static void Px4Lite_ConnectionFeedbackReset(uint32_t now_ms)
{
  memset(s_connection_feedback, 0, sizeof(s_connection_feedback));
  s_connection_feedback_start_ms = now_ms;
  s_connection_feedback_startup_done = 0U;
}

/**
 * @brief 将已有公开设备事实映射为连接可用性；返回1表示事实明确，0表示启动/禁用等未知。
 * @details GNSS未定位仍连接；SD未就绪虽为DEGRADED，却是存储可用性中断。
 *          LoRa状态已按本机在位/AUX发布，RemoteID状态来自PC8，不依赖对端报文或盲发成功。
 */
static uint8_t Px4Lite_ConnectionFeedbackFact(const Px4Lite_ModuleStatus_t *status, uint8_t *connected)
{
  Px4Lite_State_t state = status->state;
  /* 有字节但协议已失效不证明插拔，不靠损坏的数据报恢复。 */
  if (status->module_id == PX4LITE_MODULE_GNSS && state == PX4LITE_STATE_OFFLINE &&
      status->fault_code == PX4LITE_FAULT_SENSOR_INVALID) { return 0U; }
  if ((state == PX4LITE_STATE_UNINITIALIZED) || (state == PX4LITE_STATE_STARTING) ||
      (state == PX4LITE_STATE_DISABLED)) { return 0U; }
  if ((state == PX4LITE_STATE_OFFLINE) || (state == PX4LITE_STATE_FAILED)) {
    *connected = 0U;
    return 1U;
  }
  if (state == PX4LITE_STATE_ONLINE) {
    *connected = 1U;
    return 1U;
  }
  if (state == PX4LITE_STATE_DEGRADED) {
    if (status->module_id == PX4LITE_MODULE_STORAGE) {
      if (status->fault_code != PX4LITE_FAULT_STORAGE_NOT_READY) { return 0U; }
      *connected = 0U;
      return 1U;
    }
    if ((status->module_id == PX4LITE_MODULE_GNSS) || (status->module_id == PX4LITE_MODULE_IMU) ||
        (status->module_id == PX4LITE_MODULE_BARO)) {
      *connected = 1U;
      return 1U;
    }
  }
  return 0U;
}

/**
 * @brief Health只观察刚发布的一致状态副本，确认稳定边沿后登记一次声光，不访问设备。
 * @details 启动窗口只建基线，首次缺席不发拔出；未知恢复态不自行确认离线。
 *          断开候选跨STARTING保留至再次明确不可用，防止恢复重试永久掩盖拔出；
 *          插入候选遇未知则重新计时，实际正连接事实恢复即撤销待判断开。
 */
static void Px4Lite_ConnectionFeedbackObserve(const Px4Lite_ModuleStatus_t *status, uint32_t now_ms)
{
  uint32_t i;
  uint8_t startup;
  if (!s_connection_feedback_startup_done &&
      (uint32_t)(now_ms - s_connection_feedback_start_ms) >= PX4LITE_MODULE_FEEDBACK_STARTUP_MS) {
    s_connection_feedback_startup_done = 1U;
  }
  startup = (uint8_t)!s_connection_feedback_startup_done;
  for (i = 0U; i < sizeof(s_connection_feedback_ids) / sizeof(s_connection_feedback_ids[0]); ++i) {
    Px4Lite_ModuleId_t id = s_connection_feedback_ids[i];
    const Px4Lite_ModuleStatus_t *item = &status[id];
    Px4Lite_ConnectionFeedback_t *observer = &s_connection_feedback[i];
    uint8_t connected;
    if (!Px4Lite_IsModuleEnabled(id) || item->state == PX4LITE_STATE_DISABLED ||
        item->state == PX4LITE_STATE_UNINITIALIZED) {
      memset(observer, 0, sizeof(*observer));
      continue;
    }
    if (!Px4Lite_ConnectionFeedbackFact(item, &connected)) {
      if (startup || !observer->candidate_pending || observer->candidate != 0U) {
        observer->candidate_pending = 0U;
      }
      continue;
    }
    if (startup || !observer->initialized) {
      observer->initialized = 1U;
      observer->connected = connected;
      observer->candidate_pending = 0U;
      continue;
    }
    if (observer->connected == connected) {
      observer->candidate_pending = 0U;
      continue;
    }
    if (!observer->candidate_pending || observer->candidate != connected) {
      observer->candidate = connected;
      observer->candidate_rx_ms = item->last_rx_ms;
      observer->candidate_since_ms = now_ms;
      observer->candidate_pending = 1U;
      continue;
    }
    /* 第一帧立即恢复图标，提示音须再看到独立收数。孤立应答或3秒一帧不反复报插入。 */
    if (id == PX4LITE_MODULE_GNSS && connected &&
        Px4Lite_ElapsedMs(item->last_rx_ms, observer->candidate_rx_ms) < PX4LITE_HEALTH_PERIOD_MS) { continue; }
    if ((uint32_t)(now_ms - observer->candidate_since_ms) >= PX4LITE_MODULE_FEEDBACK_STABLE_MS) {
      observer->connected = connected;
      observer->candidate_pending = 0U;
      Px4Lite_StartupToneNotifyModuleConnection(connected);
    }
  }
}
#else
#define Px4Lite_ConnectionFeedbackReset(now_ms) ((void)0)
#define Px4Lite_ConnectionFeedbackObserve(status, now_ms) ((void)0)
#endif

/**
 * @brief 将模块公开状态映射为默认告警严重度。
 *
 * @param[in] state 模块公开状态。
 *
 * @return 默认告警严重度。
 */
static uint8_t Px4Lite_StateSeverity(Px4Lite_State_t state)
{
  if (state == PX4LITE_STATE_DEGRADED) { return (uint8_t)PX4LITE_SEVERITY_WARNING; }
  if (state == PX4LITE_STATE_OFFLINE) { return (uint8_t)PX4LITE_SEVERITY_ERROR; }
  if (state == PX4LITE_STATE_FAILED) { return (uint8_t)PX4LITE_SEVERITY_CRITICAL; }
  return (uint8_t)PX4LITE_SEVERITY_INFO;
}

/** @brief 在调用者持有状态临界区时同步状态、故障及共享版本；仅修改内存中的状态记录。 */
static void Px4Lite_SetStatusLocked(Px4Lite_ModuleId_t id, Px4Lite_State_t state, uint16_t fault, uint32_t now_ms)
{
  Px4Lite_ModuleStatus_t *item = &s_status[id];
  uint8_t changed = 0U;

  /* Health 的超时判断和所有者更新均不得覆盖已受理的主动关闭。 */
  if ((state != PX4LITE_STATE_DISABLED) && ((s_experiment_display.disabled_mask & MODULE_BIT(id)) != 0U)) { return; }
  if (item->state != state) {
    if (((item->state == PX4LITE_STATE_DEGRADED) || (item->state == PX4LITE_STATE_OFFLINE) || (item->state == PX4LITE_STATE_FAILED)) && (state == PX4LITE_STATE_ONLINE)) {
      if (item->recovery_count < 255U) { item->recovery_count++; }
    }
    item->state          = state;
    item->state_since_ms = now_ms;
    changed              = 1U;
  }
  if (item->fault_code != fault) {
    item->fault_code = fault;
    changed          = 1U;
  }
  if (item->severity != Px4Lite_StateSeverity(state)) {
    item->severity = Px4Lite_StateSeverity(state);
    changed        = 1U;
  }
  if (changed != 0U) { s_status_version++; }
}

/** @brief 由 Comm 登记逻辑启停并撤销仍可能被消费者读到的旧快照。 */
Px4Lite_Result_t Px4Lite_ModuleExperimentRequest(Px4Lite_ModuleId_t id, uint8_t enabled, uint32_t now_ms)
{
  Px4Lite_Result_t result = PX4LITE_OK;
  uint8_t discard_gnss = 0U;
  uint32_t bit;
  if (((uint32_t)id >= (uint32_t)PX4LITE_MODULE_COUNT) || (enabled > 1U)) { return PX4LITE_INVALID_PARAM; }
  bit = MODULE_BIT(id);
  if ((MODULE_EXPERIMENT_MASK & bit) == 0U) { return PX4LITE_INVALID_PARAM; }
  if (Px4Lite_IsModuleEnabled(id) == 0U) { return PX4LITE_NOT_READY; }
  taskENTER_CRITICAL();
  if (((s_experiment_display.disabled_mask & bit) == 0U) != (enabled != 0U)) {
    if (((s_experiment_pending & bit) != 0U) ||
        ((enabled == 0U) && ((id == PX4LITE_MODULE_IMU) || (id == PX4LITE_MODULE_BARO)) &&
         (Px4Lite_ControlModulePauseAllowed(id) == 0U))) {
      result = PX4LITE_BUSY;
    } else {
      s_experiment_pending |= bit;
      if (enabled != 0U) {
        s_experiment_display.disabled_mask &= ~bit;
        s_experiment_restarted |= bit;
        Px4Lite_SetStatusLocked(id, PX4LITE_STATE_STARTING, PX4LITE_FAULT_NONE, now_ms);
      } else {
        s_experiment_display.disabled_mask |= bit;
        Px4Lite_SetStatusLocked(id, PX4LITE_STATE_DISABLED, PX4LITE_FAULT_NONE, now_ms);
        s_status[id].last_rx_ms = 0U;
        s_status[id].last_valid_ms = 0U;
        s_status[id].consecutive_valid = 0U;
        s_status[id].consecutive_errors = 0U;
        Px4Lite_InvalidateSensorTopics(id);
        if (id == PX4LITE_MODULE_GNSS) { discard_gnss = 1U; }
        if (id == PX4LITE_MODULE_IMU) {
          s_experiment_imu_reset = 1U;
          s_lab_pending = 0U;
          s_attitude_action_request = 0U;
          s_attitude_status.measurement_valid = 0U;
        }
        if (id == PX4LITE_MODULE_REMOTE_ID) { s_experiment_display.remote_id_submitted_count = 0U; }
      }
#if PX4LITE_ENABLE_MODULE_CONNECTION_FEEDBACK
      /* 主动启停由命令成功提示，设备观察器重新建立基线。 */
      for (uint32_t i = 0U; i < sizeof(s_connection_feedback_ids) / sizeof(s_connection_feedback_ids[0]); ++i) {
        if (s_connection_feedback_ids[i] == id) { memset(&s_connection_feedback[i], 0, sizeof(s_connection_feedback[i])); }
      }
#endif
    }
  }
  taskEXIT_CRITICAL();
  if (discard_gnss != 0U) {
    Px4Lite_GnssRawUplinkDiscard();
    Px4Lite_GnssUplinkDiscard(now_ms);
  }
  return result;
}

/** @brief 由应用登记本地开启意图，服务状态只由 Comm 修改。 */
Px4Lite_Result_t Px4Lite_ModuleExperimentRequestLocalOpen(Px4Lite_ModuleId_t id)
{
  uint32_t bit;
  if ((uint32_t)id >= (uint32_t)PX4LITE_MODULE_COUNT) { return PX4LITE_INVALID_PARAM; }
  bit = MODULE_BIT(id);
  if ((MODULE_EXPERIMENT_MASK & bit) == 0U) { return PX4LITE_INVALID_PARAM; }
  if (Px4Lite_IsModuleEnabled(id) == 0U) { return PX4LITE_NOT_READY; }
  taskENTER_CRITICAL();
  s_experiment_local_open |= s_experiment_display.disabled_mask & bit;
  taskEXIT_CRITICAL();
  return PX4LITE_OK;
}

/** @brief Comm 受理本地开启；原所有者尚未取走关闭动作时保留请求，下一轮重试。 */
static void Px4Lite_ModuleExperimentRunLocalOpens(uint32_t now_ms)
{
  uint32_t pending;
  uint32_t i;
  taskENTER_CRITICAL();
  pending = s_experiment_local_open;
  taskEXIT_CRITICAL();
  if (pending == 0U) { return; }

  for (i = 0U; i < (uint32_t)PX4LITE_MODULE_COUNT; ++i) {
    uint32_t bit = MODULE_BIT(i);
    if (((pending & bit) != 0U) &&
        (Px4Lite_ModuleExperimentRequest((Px4Lite_ModuleId_t)i, 1U, now_ms) != PX4LITE_BUSY)) {
      taskENTER_CRITICAL();
      s_experiment_local_open &= ~bit;
      taskEXIT_CRITICAL();
    }
  }
}

/** @brief 只有 UART6 发出受理 ACK 才选页并登记成功声光。 */
void Px4Lite_ModuleExperimentAck(Px4Lite_ModuleId_t id, uint8_t enabled)
{
  if (enabled != 0U) {
    taskENTER_CRITICAL();
    s_experiment_display.page_module = id;
    s_experiment_display.page_sequence++;
    if (s_experiment_display.page_sequence == 0U) { s_experiment_display.page_sequence = 1U; }
    taskEXIT_CRITICAL();
  }
  Px4Lite_StartupToneNotifyRpiResult(1U);
}

/** @brief 一致复制运行开关、选页流水号及 Remote ID 提交统计。 */
void Px4Lite_ModuleExperimentCopyDisplay(Px4Lite_ModuleExperimentDisplay_t *out)
{
  taskENTER_CRITICAL();
  *out = s_experiment_display;
  taskEXIT_CRITICAL();
}

/** @brief 查询已受理的逻辑服务状态，传入已校验的模块编号。 */
uint8_t Px4Lite_ModuleExperimentEnabled(Px4Lite_ModuleId_t id)
{
  uint8_t enabled;
  taskENTER_CRITICAL();
  enabled = (uint8_t)((s_experiment_display.disabled_mask & MODULE_BIT(id)) == 0U);
  taskEXIT_CRITICAL();
  return enabled;
}

/** @brief 所有者取出切换请求；停采路径也必须推进切换。 */
static uint8_t Px4Lite_ModuleExperimentTake(Px4Lite_ModuleId_t id)
{
  uint32_t bit = MODULE_BIT(id);
  uint8_t pending;
  taskENTER_CRITICAL();
  pending = (uint8_t)((s_experiment_pending & bit) != 0U);
  s_experiment_pending &= ~bit;
  taskEXIT_CRITICAL();
  return pending;
}

/** @brief 原子更新指定模块公开状态；now_ms为本机毫秒时标。 */
static void Px4Lite_SetStatus(Px4Lite_ModuleId_t id, Px4Lite_State_t state, uint16_t fault, uint32_t now_ms)
{
  if ((uint32_t)id >= (uint32_t)PX4LITE_MODULE_COUNT) { return; }
  taskENTER_CRITICAL();
  Px4Lite_SetStatusLocked(id, state, fault, now_ms);
  taskEXIT_CRITICAL();
}

/**
 * @brief 记录传感器 I/O 错误事实，但不直接写 OFFLINE/FAILED 状态。
 *
 * @param[in] id 模块编号。
 * @param[in] now_ms 当前系统毫秒时间，当前仅用于保持接口语义。
 */
static void Px4Lite_RecordSensorIoError(Px4Lite_ModuleId_t id, uint32_t now_ms)
{
  if ((uint32_t)id >= (uint32_t)PX4LITE_MODULE_COUNT) { return; }

  /*
     * 这里只记录硬件事实（错误计数）。公开 ONLINE/OFFLINE 状态的单写者是 Health，
     * 它根据模块超时判断 OFFLINE，避免一次瞬时 I/O 抖动导致显示反复清空。
     */
  (void)now_ms;

  taskENTER_CRITICAL();
  s_status[id].error_count++;
  s_status[id].consecutive_valid = 0U;
  if (s_status[id].consecutive_errors < 65535U) { s_status[id].consecutive_errors++; }
  s_status_version++;
  taskEXIT_CRITICAL();
}

/**
 * @brief 复位 Framework 模块状态、统计计数、启动时间和附加连接提示基线。
 */
Px4Lite_Result_t Px4Lite_ModulesInit(void)
{
  uint32_t i;

  memset(s_status, 0, sizeof(s_status));
  memset(&s_drive_power_sample, 0, sizeof(s_drive_power_sample));
  memset(&s_experiment_display, 0, sizeof(s_experiment_display));
  s_experiment_pending = 0U;
  s_experiment_local_open = 0U;
  s_experiment_restarted = 0U;
  s_experiment_imu_reset = 0U;
  for (i = 0U; i < (uint32_t)PX4LITE_MODULE_COUNT; ++i) {
    s_status[i].module_id = (Px4Lite_ModuleId_t)i;
    s_status[i].state     = (Px4Lite_IsModuleEnabled((Px4Lite_ModuleId_t)i) != 0U) ? PX4LITE_STATE_UNINITIALIZED : PX4LITE_STATE_DISABLED;
    if (s_status[i].state == PX4LITE_STATE_DISABLED) { s_experiment_display.disabled_mask |= MODULE_EXPERIMENT_MASK & MODULE_BIT(i); }
  }

  s_status_version       = 1U;
  s_gnss_sequence        = 0U;
#if PX4LITE_ENABLE_GNSS
  memset(&s_gnss_link, 0, sizeof(s_gnss_link));
#endif
  s_imu_sequence         = 0U;
  s_baro_sequence        = 0U;
#if PX4LITE_ENABLE_BATTERY
  memset(s_power_facts, 0, sizeof(s_power_facts));
#endif
  s_navigation_sequence  = 0U;
  s_health_sequence      = 0U;
#if PX4LITE_ENABLE_IMU
  memset((void *)&s_imu_read_timing, 0, sizeof(s_imu_read_timing));
#endif
  s_last_baro_work_ms    = 0U;
  s_baro_work_started    = 0U;
  s_start_ms             = Px4Lite_PlatformGetMs();
  Px4Lite_ConnectionFeedbackReset(s_start_ms);
  return PX4LITE_OK;
}

/**
 * @brief 根据初始化结果设置一个传感器模块的初始 Framework 状态。
 */
static void Px4Lite_PublishInitState(Px4Lite_ModuleId_t id, Px4Lite_Result_t init_result, uint32_t now_ms)
{
  Px4Lite_SetStatus(id, (init_result == PX4LITE_OK) ? PX4LITE_STATE_STARTING : PX4LITE_STATE_FAILED, (init_result == PX4LITE_OK) ? 0U : PX4LITE_FAULT_SENSOR_INIT, now_ms);
}

/**
 * @brief 注册表 init 回调：启动 GNSS 设备并发布初始状态。
 */
Px4Lite_Result_t Px4Lite_GnssModuleInit(void)
{
#if PX4LITE_ENABLE_GNSS
  Px4Lite_PublishInitState(PX4LITE_MODULE_GNSS, Px4Lite_GnssInit(), Px4Lite_PlatformGetMs());
#endif
  return PX4LITE_OK;
}

/**
 * @brief 注册表 init 回调：启动 IMU 设备并发布初始状态。
 */
Px4Lite_Result_t Px4Lite_ImuModuleInit(void)
{
#if PX4LITE_ENABLE_IMU
  Px4Lite_PublishInitState(PX4LITE_MODULE_IMU, Px4Lite_ImuInit(), Px4Lite_PlatformGetMs());
#endif
  return PX4LITE_OK;
}

/**
 * @brief 注册表 init 回调：启动气压计设备并发布初始状态。
 */
Px4Lite_Result_t Px4Lite_BaroModuleInit(void)
{
#if PX4LITE_ENABLE_BARO
  Px4Lite_PublishInitState(PX4LITE_MODULE_BARO, Px4Lite_BaroInit(), Px4Lite_PlatformGetMs());
#endif
  return PX4LITE_OK;
}

/**
 * @brief 注册表 init 回调：启动电源/ADC 设备并发布初始状态。
 */
Px4Lite_Result_t Px4Lite_BatteryModuleInit(void)
{
#if PX4LITE_ENABLE_BATTERY
  Px4Lite_PublishInitState(PX4LITE_MODULE_BATTERY, Px4Lite_BatteryInit(), Px4Lite_PlatformGetMs());
#endif
  return PX4LITE_OK;
}

Px4Lite_Result_t Px4Lite_AlarmModuleInit(void)
{
#if PX4LITE_ENABLE_ALARM
  uint32_t now_ms         = Px4Lite_PlatformGetMs();
  Px4Lite_Result_t result = Px4Lite_AlarmInit(now_ms);

  Px4Lite_SetStatus(PX4LITE_MODULE_ALARM, (result == PX4LITE_OK) ? PX4LITE_STATE_ONLINE : PX4LITE_STATE_FAILED, (result == PX4LITE_OK) ? PX4LITE_FAULT_NONE : PX4LITE_FAULT_SYSTEM_SELF_CHECK, now_ms);
  return result;
#else
  return PX4LITE_OK;
#endif
}

/*
 * recover 回调由 Health 侧恢复监视器调用。它们必须保持轻量，只请求所属模块的
 * Service 在本任务中执行 re-init，不能在 Health 任务里访问共享总线。
 */
/**
 * @brief 二次核对当前GNSS状态后登记owner恢复，丢弃监视器持有的过期离线判断。
 * @details 高优先级sensor可在监视器复制状态后恢复；本临界区只检查状态和置请求标志，
 *          不访问串口。owner仍须检查尚未解析的新字节，不能仅依赖此处状态门禁。
 */
Px4Lite_Result_t Px4Lite_GnssRecover(void)
{
#if PX4LITE_ENABLE_GNSS
  taskENTER_CRITICAL();
  if (s_status[PX4LITE_MODULE_GNSS].state != PX4LITE_STATE_OFFLINE &&
      s_status[PX4LITE_MODULE_GNSS].state != PX4LITE_STATE_FAILED) {
    taskEXIT_CRITICAL();
    return PX4LITE_IDLE;
  }
  Px4Lite_GnssRequestReinit();
  taskEXIT_CRITICAL();
#endif
  return PX4LITE_OK;
}

Px4Lite_Result_t Px4Lite_ImuRecover(void)
{
#if PX4LITE_ENABLE_IMU
  Px4Lite_ImuRequestReinit();
#endif
  return PX4LITE_OK;
}

Px4Lite_Result_t Px4Lite_BaroRecover(void)
{
#if PX4LITE_ENABLE_BARO
  Px4Lite_BaroRequestReinit();
#endif
  return PX4LITE_OK;
}

Px4Lite_Result_t Px4Lite_BatteryRecover(void)
{
#if PX4LITE_ENABLE_BATTERY
  Px4Lite_BatteryRequestReinit();
#endif
  return PX4LITE_OK;
}

Px4Lite_Result_t Px4Lite_LoraRecover(void)
{
#if PX4LITE_ENABLE_LORA && PX4LITE_LORA_RECOVERY_ENABLE
  Px4Lite_LoRaRequestReinit();
#endif
  return PX4LITE_OK;
}

Px4Lite_Result_t Px4Lite_RemoteIdRecover(void)
{
#if PX4LITE_ENABLE_REMOTE_ID
  s_remoteid_reinit_requested = 1U;
#endif
  return PX4LITE_OK;
}

#if PX4LITE_ENABLE_BATTERY
/** @brief 返回启用的电源输入位图；bit0/bit1 保持既有第一、第二组身份。 */
static uint8_t Px4Lite_PowerEnabledMask(void)
{
  return (uint8_t)((PX4LITE_ENABLE_BATTERY1 ? 1U : 0U) |
                   (PX4LITE_ENABLE_BATTERY2 ? 2U : 0U));
}

/**
 * @brief 用启用通道的事实更新唯一电源服务状态，不让禁用组触发离线恢复。
 * @param[in] now_ms 当前真实毫秒时间。
 * @note 仅 sensor 在产生新样本后调用，只提升 ONLINE/DEGRADED；无新鲜样本时
 *       保留已有状态，最终超时仍由 Health 判定。两组均启用时，任一缺测或 I/O
 *       失败使服务降级；最近新鲜样本维持服务心跳，不替失败组更新 topic 年龄。
 */
static void Px4Lite_PowerPublishStatus(uint32_t now_ms)
{
  uint8_t enabled = Px4Lite_PowerEnabledMask();
  uint8_t fresh = 0U;
  uint8_t io_failed = 0U;
  uint8_t low_voltage = 0U;
  uint8_t index;
  uint32_t latest_ms = 0U;
  uint32_t latest_age = UINT32_MAX;

  for (index = 0U; index < 2U; ++index) {
    const Px4Lite_PowerChannelFact_t *fact = &s_power_facts[index];
    uint8_t bit = (uint8_t)(1U << index);
    uint32_t age;
    if ((enabled & bit) == 0U) { continue; }
    if (fact->io_failed != 0U) { io_failed = 1U; }
    if (fact->sample_seen == 0U) { continue; }
    age = Px4Lite_ElapsedMs(now_ms, fact->sample_time_ms);
    if (age > PX4LITE_BATTERY_MAX_AGE_MS) { continue; }
    fresh |= bit;
    if (fact->low_voltage != 0U) { low_voltage = 1U; }
    if (age < latest_age) { latest_age = age; latest_ms = fact->sample_time_ms; }
  }
  if (fresh == 0U) { return; }

  taskENTER_CRITICAL();
  s_status[PX4LITE_MODULE_BATTERY].last_rx_ms = latest_ms;
  s_status[PX4LITE_MODULE_BATTERY].last_valid_ms = latest_ms;
  if ((fresh == enabled) && (io_failed == 0U)) {
    s_status[PX4LITE_MODULE_BATTERY].consecutive_errors = 0U;
    if (s_status[PX4LITE_MODULE_BATTERY].consecutive_valid < 65535U) {
      s_status[PX4LITE_MODULE_BATTERY].consecutive_valid++;
    }
  } else {
    s_status[PX4LITE_MODULE_BATTERY].consecutive_valid = 0U;
  }
  s_status_version++;
  taskEXIT_CRITICAL();

  if ((fresh != enabled) || (io_failed != 0U) || (low_voltage != 0U)) {
    Px4Lite_SetStatus(PX4LITE_MODULE_BATTERY, PX4LITE_STATE_DEGRADED, PX4LITE_FAULT_SENSOR_INVALID, now_ms);
  } else {
    Px4Lite_SetStatus(PX4LITE_MODULE_BATTERY, PX4LITE_STATE_ONLINE, PX4LITE_FAULT_NONE, now_ms);
  }
}

/**
 * @brief sensor 按固定周期采集启用输入，禁用组不读取、不发布、不累计故障。
 * @param[in] now_ms 本轮调度的真实毫秒时间。
 * @details 电流失败仍发布可用电压及 current_valid=0，供 Control 按电压保护；
 *          电流失败或平台参考回退时记录I/O错误并降级；参考回退的电压仍为兼容估算值。
 *          第二组始终发布Battery2，不映射到第一组。
 *          第二组BUSY只继续恢复阶段，不累计错误；NOT_READY代表本轮已确认无有效输入，
 *          OVERFLOW代表正式ADC量程越界并累计I/O错误；两者均立即发布该组失效快照，
 *          不把内部零占位数作为有效0V/0A，不延长饱和之前的有效样本。
 *          Battery2 电压 I/O 失败保留历史读数，立即撤销其电机准入资格。
 */
static void Px4Lite_PowerWorkRun(uint32_t now_ms)
{
  uint8_t enabled = Px4Lite_PowerEnabledMask();
  uint8_t index;
  uint8_t published = 0U;

  for (index = 0U; index < 2U; ++index) {
    Px4Lite_PowerChannelFact_t *fact = &s_power_facts[index];
    Px4Lite_BatteryStatus_t sample;
    Px4Lite_Result_t result;
    if ((enabled & (uint8_t)(1U << index)) == 0U) { continue; }
    if ((fact->work_started != 0U) && (fact->retry_pending == 0U) &&
        ((uint32_t)(now_ms - fact->last_work_ms) < PX4LITE_BATTERY_WORK_PERIOD_MS)) { continue; }
    fact->work_started = 1U;
    if (fact->retry_pending == 0U) { fact->last_work_ms = now_ms; }
    memset(&sample, 0, sizeof(sample));
    result = (index == 0U) ? Px4Lite_BatteryRead(&sample) : Px4Lite_Battery2Read(&sample);
    if ((index == 1U) && (result == PX4LITE_BUSY)) {
      taskENTER_CRITICAL();
      s_drive_power_sample.state = PX4LITE_DRIVE_POWER_PENDING;
      s_drive_power_sample.measured_ms = now_ms;
      s_drive_power_sample.voltage_mv = 0U;
      taskEXIT_CRITICAL();
      fact->retry_pending = 1U;
      continue;
    }
    fact->retry_pending = 0U;
    if (result == PX4LITE_OK) {
      fact->sample_seen = 1U;
      fact->sample_time_ms = sample.header.sample_time_ms;
      fact->low_voltage = sample.low_voltage;
      fact->io_failed = ((sample.current_valid == 0U) ||
                         ((sample.header.flags & PX4LITE_DATA_DEGRADED) != 0U)) ? 1U : 0U;
      fact->sequence++;
      if (fact->sequence == 0U) { fact->sequence = 1U; }
      sample.header.publish_time_ms = Px4Lite_PlatformGetMs();
      sample.header.sequence = fact->sequence;
      sample.header.device_id = (uint16_t)PX4LITE_MODULE_BATTERY;
      sample.header.valid = 1U;
      sample.header.quality = ((sample.low_voltage != 0U) || (fact->io_failed != 0U)) ? 50U : 100U;
      sample.header.flags = PX4LITE_DATA_VALID;
      if (sample.header.quality != 100U) { sample.header.flags |= PX4LITE_DATA_DEGRADED; }
      if (index == 0U) { Px4Lite_PublishBattery(&sample); }
      else { Px4Lite_PublishBattery2(&sample); }
      if (fact->io_failed != 0U) { Px4Lite_RecordSensorIoError(PX4LITE_MODULE_BATTERY, now_ms); }
      published = 1U;
    } else if ((index == 1U) && ((result == PX4LITE_NOT_READY) || (result == PX4LITE_OVERFLOW))) {
      /* 未供电与超量程都撤销测量，但超量程单独保留I/O故障，不冒充低电压或缺席。 */
      if ((fact->sample_seen != 0U) || (fact->sequence == 0U)) {
        fact->sequence++;
        if (fact->sequence == 0U) { fact->sequence = 1U; }
        sample.header.sequence = fact->sequence;
        sample.header.publish_time_ms = Px4Lite_PlatformGetMs();
        sample.header.device_id = (uint16_t)PX4LITE_MODULE_BATTERY;
        /* memset形成header.valid=0/flags=0/current_valid=0，消费者沿既有链显示N/A。 */
        Px4Lite_PublishBattery2(&sample);
        published = 1U;
      }
      fact->sample_seen = 0U;
      fact->io_failed = (result == PX4LITE_OVERFLOW) ? 1U : 0U;
      fact->low_voltage = 0U;
      if (result == PX4LITE_OVERFLOW) { Px4Lite_RecordSensorIoError(PX4LITE_MODULE_BATTERY, now_ms); }
    } else if (result == PX4LITE_IO_ERROR) {
#if PX4LITE_ENABLE_BATTERY2
      if (index == 1U) { Px4Lite_MarkBattery2VoltageIoFault(); }
#endif
      fact->io_failed = 1U;
      Px4Lite_RecordSensorIoError(PX4LITE_MODULE_BATTERY, now_ms);
    }
    if (index == 1U && result != PX4LITE_IDLE) {
      /* 先发布原 Battery2 输出门禁事实，再让校准看到同轮动力状态。 */
      Px4Lite_DrivePowerState_t state = PX4LITE_DRIVE_POWER_FAULT;
      if (result == PX4LITE_OK) { state = PX4LITE_DRIVE_POWER_ON; }
      else if (result == PX4LITE_NOT_READY) { state = PX4LITE_DRIVE_POWER_OFF; }
      taskENTER_CRITICAL();
      s_drive_power_sample.state = state;
      s_drive_power_sample.measured_ms = (state == PX4LITE_DRIVE_POWER_ON) ? sample.header.sample_time_ms : now_ms;
      s_drive_power_sample.voltage_mv = sample.voltage_mv;
      taskEXIT_CRITICAL();
    }
  }
  if (published != 0U) { Px4Lite_PowerPublishStatus(Px4Lite_PlatformGetMs()); }
}
#endif

/**
 * @brief 执行一次传感器采集和发布周期。
 * @details 外设调用可能同步等待；记录整轮经过时间（含抢占），不含任务周期等待。
 *          仅sensor任务调用，不可重入；测量暂存为其独占静态对象且每轮清零。
 *          topic和IMU FIFO均同步复制完整样本，不向任何消费者借用暂存地址。
 */
void Px4Lite_SensorWorkRun(uint32_t now_ms)
{
  uint32_t work_started_us = Px4Lite_PlatformGetUs();
#if PX4LITE_ENABLE_GNSS
  /** @brief sensor所有者的GNSS采集暂存，发布时完整复制，不跨任务共享。 */
  static Px4Lite_SensorGnss_t gnss;
  Px4Lite_Result_t result = PX4LITE_IDLE;

  if (Px4Lite_ModuleExperimentTake(PX4LITE_MODULE_GNSS) != 0U) {
    uint8_t enabled = Px4Lite_ModuleExperimentEnabled(PX4LITE_MODULE_GNSS);
    Px4Lite_Result_t transition = Px4Lite_GnssSetExperimentEnabled(enabled);
    taskENTER_CRITICAL();
    memset(&s_gnss_link, 0, sizeof(s_gnss_link));
    taskEXIT_CRITICAL();
    if (enabled != 0U) { Px4Lite_PublishInitState(PX4LITE_MODULE_GNSS, transition, now_ms); }
  }
  if (Px4Lite_ModuleExperimentEnabled(PX4LITE_MODULE_GNSS) != 0U) {
    memset(&gnss, 0, sizeof(gnss));
    result = Px4Lite_GnssRead(&gnss);
    if (result != PX4LITE_OK && gnss.byte_seen) {
      taskENTER_CRITICAL();
      s_gnss_link.byte_seen = 1U;
      s_gnss_link.last_byte_ms = gnss.last_byte_ms;
      taskEXIT_CRITICAL();
    }
  }

  if (result == PX4LITE_OK) {
    /* 零测量时刻合法；链路活动和各测量时间戳分别保留。 */
    gnss.header.publish_time_ms = now_ms;
    gnss.header.sequence        = ++s_gnss_sequence;
    gnss.header.device_id       = (uint16_t)PX4LITE_MODULE_GNSS;
    gnss.header.valid           = 1U;
    gnss.header.quality         = Px4Lite_GnssQuality(&gnss);
    gnss.header.flags           = PX4LITE_DATA_VALID;
    if (gnss.fix_type == 0U) { gnss.header.flags |= PX4LITE_DATA_DEGRADED; }
    Px4Lite_PublishGnss(&gnss);

    taskENTER_CRITICAL();
    s_gnss_link.fast = gnss.fast_stream;
    s_gnss_link.byte_seen = gnss.byte_seen;
    s_gnss_link.last_byte_ms = gnss.last_byte_ms;
    s_status[PX4LITE_MODULE_GNSS].last_rx_ms         = gnss.last_rx_ms;
    s_status[PX4LITE_MODULE_GNSS].consecutive_errors = 0U;
    if (s_status[PX4LITE_MODULE_GNSS].consecutive_valid < 65535U) { s_status[PX4LITE_MODULE_GNSS].consecutive_valid++; }
    if ((gnss.valid_mask & PX4LITE_GNSS_VALID_POSITION) != 0U) { s_status[PX4LITE_MODULE_GNSS].last_valid_ms = gnss.position_update_ms; }
    s_status_version++;
    Px4Lite_SetStatusLocked(PX4LITE_MODULE_GNSS, (gnss.fix_type != 0U) ? PX4LITE_STATE_ONLINE : PX4LITE_STATE_DEGRADED,
                            (gnss.fix_type != 0U) ? 0U : PX4LITE_FAULT_SENSOR_NO_FIX, now_ms);
    taskEXIT_CRITICAL();
  } else if (result == PX4LITE_IO_ERROR) {
    Px4Lite_RecordSensorIoError(PX4LITE_MODULE_GNSS, now_ms);
  }
#endif

#if PX4LITE_ENABLE_IMU
  if (Px4Lite_ModuleExperimentTake(PX4LITE_MODULE_IMU) != 0U) {
    if (Px4Lite_ModuleExperimentEnabled(PX4LITE_MODULE_IMU) != 0U) {
      s_imu_read_timing.started = 0U;
      (void)Px4Lite_ImuModuleInit();
    } else {
      Px4Lite_Bmi088UplinkInvalidate();
    }
  }
  /* 10 ms 固定截止时刻由 SensorTask 的 work item 管理，迟到一轮不改变下一轮计划。 */
  if (Px4Lite_ModuleExperimentEnabled(PX4LITE_MODULE_IMU) != 0U) {
    /** @brief sensor所有者的IMU采集暂存，PushImu同步复制到FIFO及latest槽。 */
    static Px4Lite_SensorImu_t imu;
    Px4Lite_Result_t result;

    if (s_imu_read_timing.started) {
      uint32_t interval_ms = now_ms - s_imu_read_timing.last_attempt_ms;
      if (interval_ms > s_imu_read_timing.longest_interval_ms) {
        s_imu_read_timing.longest_interval_ms = interval_ms;
      }
      if (interval_ms >= 2U * PX4LITE_SENSOR_WORK_PERIOD_MS) { s_imu_read_timing.delayed_attempts++; }
    }
    s_imu_read_timing.started = 1U;
    s_imu_read_timing.last_attempt_ms = now_ms;
    memset(&imu, 0, sizeof(imu));
    result = Px4Lite_ImuRead(&imu);
    if (result == PX4LITE_OK) {
      imu.header.sample_time_ms  = (imu.header.sample_time_ms != 0U) ? imu.header.sample_time_ms : now_ms;
      imu.header.publish_time_ms = now_ms;
      imu.header.sequence        = ++s_imu_sequence;
      imu.header.device_id       = (uint16_t)PX4LITE_MODULE_IMU;
      imu.header.valid           = 1U;
      imu.header.quality         = 100U;
      imu.header.flags           = PX4LITE_DATA_VALID;
      (void)Px4Lite_PushImu(&imu);

      taskENTER_CRITICAL();
      s_status[PX4LITE_MODULE_IMU].last_rx_ms         = imu.header.sample_time_ms;
      s_status[PX4LITE_MODULE_IMU].last_valid_ms      = imu.header.sample_time_ms;
      s_status[PX4LITE_MODULE_IMU].consecutive_errors = 0U;
      if (s_status[PX4LITE_MODULE_IMU].consecutive_valid < 65535U) { s_status[PX4LITE_MODULE_IMU].consecutive_valid++; }
      s_status_version++;
      taskEXIT_CRITICAL();

      Px4Lite_SetStatus(PX4LITE_MODULE_IMU, PX4LITE_STATE_ONLINE, PX4LITE_FAULT_NONE, now_ms);
    } else if (result == PX4LITE_IO_ERROR) {
      Px4Lite_RecordSensorIoError(PX4LITE_MODULE_IMU, now_ms);
    } else if (result == PX4LITE_IDLE) {
      s_imu_read_timing.no_sample++;
    }
  }
#endif

#if PX4LITE_ENABLE_BARO
  if ((Px4Lite_ModuleExperimentTake(PX4LITE_MODULE_BARO) != 0U) &&
      (Px4Lite_ModuleExperimentEnabled(PX4LITE_MODULE_BARO) != 0U)) {
    s_baro_work_started = 0U;
    (void)Px4Lite_BaroModuleInit();
  }
  if (Px4Lite_ModuleExperimentEnabled(PX4LITE_MODULE_BARO) != 0U) {
    /** @brief sensor所有者的气压采集暂存，PublishBaro同步复制到topic。 */
    static Px4Lite_SensorBaro_t baro;
    Px4Lite_Result_t result;
    uint8_t start_measurement = 0U;

    /* 每拍推进转换；只按采样周期发许可，失败也等待下个周期，避免 10 ms 重触发。 */
    if ((s_baro_work_started == 0U) || ((uint32_t)(now_ms - s_last_baro_work_ms) >= PX4LITE_BARO_WORK_PERIOD_MS)) {
      s_last_baro_work_ms = now_ms;
      s_baro_work_started = 1U;
      start_measurement = 1U;
    }
    memset(&baro, 0, sizeof(baro));
    result = Px4Lite_BaroRead(&baro, start_measurement);
    if (result == PX4LITE_OK) {
      baro.header.publish_time_ms = Px4Lite_PlatformGetMs();
      baro.header.sequence        = ++s_baro_sequence;
      baro.header.device_id       = (uint16_t)PX4LITE_MODULE_BARO;
      baro.header.valid           = 1U;
      baro.header.quality         = 100U;
      baro.header.flags           = PX4LITE_DATA_VALID;
      Px4Lite_PublishBaro(&baro);

      taskENTER_CRITICAL();
      s_status[PX4LITE_MODULE_BARO].last_rx_ms         = baro.header.sample_time_ms;
      s_status[PX4LITE_MODULE_BARO].last_valid_ms      = baro.header.sample_time_ms;
      s_status[PX4LITE_MODULE_BARO].consecutive_errors = 0U;
      if (s_status[PX4LITE_MODULE_BARO].consecutive_valid < 65535U) { s_status[PX4LITE_MODULE_BARO].consecutive_valid++; }
      s_status_version++;
      taskEXIT_CRITICAL();

      Px4Lite_SetStatus(PX4LITE_MODULE_BARO, PX4LITE_STATE_ONLINE, PX4LITE_FAULT_NONE, now_ms);
    } else if (result == PX4LITE_IO_ERROR) {
      Px4Lite_RecordSensorIoError(PX4LITE_MODULE_BARO, now_ms);
    }
  }
#endif

#if PX4LITE_ENABLE_BATTERY
  Px4Lite_PowerWorkRun(now_ms);
#endif

#if !PX4LITE_ENABLE_GNSS && !PX4LITE_ENABLE_IMU && !PX4LITE_ENABLE_BARO && !PX4LITE_ENABLE_BATTERY
  (void)now_ms;
#endif
  Px4Lite_RuntimeReportSensorWork(Px4Lite_PlatformGetUs() - work_started_us);
}

/**
 * @brief 初始化估计器模块状态。
 */
Px4Lite_Result_t Px4Lite_EstimatorInit(void)
{
  s_navigation_last_valid_mask = 0U;
  s_navigation_last_fix = 0U;
  memset(s_navigation_attitude_cache, 0, sizeof(s_navigation_attitude_cache));
  Px4Lite_AttitudeInit(&s_attitude_state);
  Px4Lite_ImuLabInit(&s_lab_measurement);
  s_lab_pending = s_lab_writing = s_lab_visible = 0U;
  s_attitude_action_request = 0U;
  memset(&s_attitude_status, 0, sizeof(s_attitude_status));
  Px4Lite_SetStatus(PX4LITE_MODULE_ESTIMATOR, PX4LITE_STATE_ONLINE, PX4LITE_FAULT_NONE, Px4Lite_PlatformGetMs());
  return PX4LITE_OK;
}

/** @brief 旧入口对应相对观察基准，不再冒充陀螺校准。 */
Px4Lite_Result_t Px4Lite_RequestAttitudeLevelCalibration(void)
{
  return Px4Lite_RequestAttitudeAction(PX4LITE_ATTITUDE_ACTION_ZERO);
}

/** @brief 排队一个明确操作；没有新鲜测量、请求未消费或正在校准时立即拒绝。 */
Px4Lite_Result_t Px4Lite_RequestAttitudeAction(Px4Lite_AttitudeAction_t action)
{
  uint32_t now_ms = Px4Lite_PlatformGetMs();
  if ((action < PX4LITE_ATTITUDE_ACTION_BIAS) || (action > PX4LITE_ATTITUDE_ACTION_MODE)) { return PX4LITE_INVALID_PARAM; }
  taskENTER_CRITICAL();
  if (((action == PX4LITE_ATTITUDE_ACTION_MODE || action == PX4LITE_ATTITUDE_ACTION_BIAS) &&
       (s_lab_pending || s_lab_writing || s_attitude_status.bias_locked)) ||
      (s_attitude_action_request != 0U) || (s_attitude_status.phase == PX4LITE_ATTITUDE_REQUESTED) ||
      (s_attitude_status.phase == PX4LITE_ATTITUDE_WAIT_STILL) || (s_attitude_status.phase == PX4LITE_ATTITUDE_COLLECTING)) {
    taskEXIT_CRITICAL();
    Px4Lite_AttitudeLogRejected(action, PX4LITE_BUSY, now_ms);
    return PX4LITE_BUSY;
  }
  if (((s_experiment_display.disabled_mask & MODULE_BIT(PX4LITE_MODULE_IMU)) != 0U) ||
      (action == PX4LITE_ATTITUDE_ACTION_BIAS && s_attitude_status.bias_mode == PX4LITE_BIAS_OFF) ||
      (s_attitude_status.measurement_valid == 0U) ||
      ((uint32_t)(now_ms - s_attitude_status.last_sample_ms) > PX4LITE_IMU_MAX_AGE_MS)) {
    taskEXIT_CRITICAL();
    Px4Lite_AttitudeLogRejected(action, PX4LITE_NOT_READY, now_ms);
    return PX4LITE_NOT_READY;
  }
  s_attitude_action_request = (uint8_t)action;
  s_attitude_status.action = (uint8_t)action;
  s_attitude_status.phase = PX4LITE_ATTITUDE_REQUESTED;
  s_attitude_status.reason = PX4LITE_ATTITUDE_REASON_NONE;
  s_attitude_status.progress = 0U;
  taskEXIT_CRITICAL();
  return PX4LITE_OK;
}

/** @brief 只复制快照，不从其他任务访问估计器内部状态。 */
Px4Lite_Result_t Px4Lite_CopyAttitudeStatus(Px4Lite_AttitudeStatus_t *out)
{
  if (out == 0) { return PX4LITE_INVALID_PARAM; }
  taskENTER_CRITICAL(); *out = s_attitude_status; taskEXIT_CRITICAL();
  return PX4LITE_OK;
}

/** @brief 只复制请求。启停和参数在估计任务串行生效，不占用姿态操作槽。 */
Px4Lite_Result_t Px4Lite_RequestImuLab(const Px4Lite_ImuLabRequest_t *request)
{
  Px4Lite_Result_t result = PX4LITE_OK;
  uint32_t now;
  if (!request || request->action > IMULAB_RECORD_CLEAR) { return PX4LITE_INVALID_PARAM; }
  now = Px4Lite_PlatformGetMs();
  taskENTER_CRITICAL();
  if (!PX4LITE_ENABLE_IMU || s_experiment_imu_reset ||
      (s_experiment_display.disabled_mask & MODULE_BIT(PX4LITE_MODULE_IMU))) {
    result = PX4LITE_NOT_READY;
  } else if ((request->action == IMULAB_LATCH || request->action == IMULAB_START ||
              request->action == IMULAB_RECORD) &&
             (s_lab_writing || s_attitude_status.phase == PX4LITE_ATTITUDE_WAIT_STILL ||
              s_attitude_status.phase == PX4LITE_ATTITUDE_COLLECTING ||
              (s_attitude_status.phase == PX4LITE_ATTITUDE_REQUESTED &&
               (s_attitude_status.action == PX4LITE_ATTITUDE_ACTION_BIAS ||
                s_attitude_status.action == PX4LITE_ATTITUDE_ACTION_MODE)))) {
    result = PX4LITE_BUSY;
  } else if ((request->action == IMULAB_LATCH || request->action == IMULAB_START ||
              request->action == IMULAB_RECORD) && !s_attitude_status.measurement_valid) {
    result = PX4LITE_NOT_READY;
  } else if (s_lab_pending) {
    result = PX4LITE_BUSY;
  } else {
    s_lab_command = *request;
    s_lab_command_ms = now;
    s_lab_pending = 1U;
  }
  taskEXIT_CRITICAL();
  return result;
}

/** @brief 读者只取当前一组。短时暂停任务切换，不屏蔽采样和串口中断。 */
Px4Lite_Result_t Px4Lite_CopyImuLab(uint8_t group, Px4Lite_ImuLabView_t *out, uint32_t now_ms)
{
  Px4Lite_Result_t result;
  if (!out || group >= IMULAB_GROUPS) { return PX4LITE_INVALID_PARAM; }
  vTaskSuspendAll();
  if (!PX4LITE_ENABLE_IMU || s_experiment_imu_reset ||
      (s_experiment_display.disabled_mask & MODULE_BIT(PX4LITE_MODULE_IMU))) {
    result = PX4LITE_NOT_READY;
  } else if (s_lab_writing) {
    result = PX4LITE_BUSY;
  } else {
    s_lab_visible = 1U;
    s_lab_seen_ms = now_ms;
    result = Px4Lite_ImuLabRead(&s_lab_measurement, group, out, now_ms);
    out->pending = s_lab_pending;
  }
  (void)xTaskResumeAll();
  return result;
}

/** @brief 每次复制一条已经完成的记录，接收者无需为十条数据重复预留空间。 */
Px4Lite_Result_t Px4Lite_CopyImuRecord(uint8_t index, Px4Lite_ImuLabFrame_t *out)
{
  Px4Lite_Result_t result;
  if (!out || index >= IMULAB_RECORD_CAPACITY) { return PX4LITE_INVALID_PARAM; }
  vTaskSuspendAll();
  if (!PX4LITE_ENABLE_IMU || s_experiment_imu_reset ||
      (s_experiment_display.disabled_mask & MODULE_BIT(PX4LITE_MODULE_IMU))) {
    result = PX4LITE_NOT_READY;
  } else if (s_lab_writing) {
    result = PX4LITE_BUSY;
  } else {
    result = Px4Lite_ImuLabRecord(&s_lab_measurement, index, out);
  }
  (void)xTaskResumeAll();
  return result;
}

/** @brief 估计周期开始时取一次命令。停止命令在消费截止时刻之前的在途样本后生效。 */
static ImuLabCycle_t ImuLab_BeginCycle(uint32_t now, uint8_t reset, uint32_t *stop_ms)
{
  Px4Lite_ImuLabRequest_t request;
  uint8_t pending;
  uint32_t requested;
  taskENTER_CRITICAL();
  s_lab_writing = 1U;
  pending = s_lab_pending;
  request = s_lab_command;
  requested = s_lab_command_ms;
  /* 一轮只能取八帧。停止指令保留原截止时刻，直到这一时刻以前的帧全部处理完。 */
  if (reset || (request.action != IMULAB_STOP && request.action != IMULAB_RECORD_STOP)) {
    s_lab_pending = 0U;
  }
  if (s_lab_visible && (uint32_t)(now - s_lab_seen_ms) > 1500U) { s_lab_visible = 0U; }
  taskEXIT_CRITICAL();
  /* 常规超时在消费后判定，避免调度抖动时把 FIFO 内有效的到期样本提前判作断流。 */
  if (reset) { Px4Lite_ImuLabService(&s_lab_measurement, now, 1U); }
  if (pending && !reset) {
    if (request.action == IMULAB_STOP || request.action == IMULAB_RECORD_STOP) {
      *stop_ms = requested;
      return request.action == IMULAB_STOP ? LAB_STOP_AT_TIME : LAB_RECORD_STOP_AT_TIME;
    }
    (void)Px4Lite_ImuLabCommand(&s_lab_measurement, &request, requested);
    return LAB_FEED;
  }
  return (s_lab_visible || s_lab_measurement.latch_pending ||
          s_lab_measurement.record_phase == IMULAB_WAIT || s_lab_measurement.record_phase == IMULAB_RUNNING ||
          s_lab_measurement.phase == IMULAB_WAIT || s_lab_measurement.phase == IMULAB_RUNNING) ? LAB_FEED : LAB_SKIP;
}

/** @brief 按请求只终止记录或统计，后续样本仍向其他消费者提供。 */
static void ImuLab_StopAt(ImuLabCycle_t mode, uint32_t stop_ms)
{
  static const Px4Lite_ImuLabRequest_t stop = {IMULAB_STOP, 0U, 0U, 0U, 0U, 0U};
  static const Px4Lite_ImuLabRequest_t stop_records = {IMULAB_RECORD_STOP, 0U, 0U, 0U, 0U, 0U};
  (void)Px4Lite_ImuLabCommand(&s_lab_measurement,
                             mode == LAB_RECORD_STOP_AT_TIME ? &stop_records : &stop, stop_ms);
  taskENTER_CRITICAL();
  s_lab_pending = 0U;
  taskEXIT_CRITICAL();
}

/**
 * @brief 消费姿态操作和 IMU FIFO，结合新鲜 GNSS 发布测量 Navigation 快照。
 */
void Px4Lite_EstimatorRun(uint32_t now_ms)
{
  static uint32_t last_gnss_sequence;
  Px4Lite_SensorGnss_t gnss;
  Px4Lite_SensorImu_t imu;
  Px4Lite_VehicleNavigation_t navigation;
  uint8_t publish_navigation = 0U;
  uint8_t attitude_updated   = 0U;
  uint8_t imu_pop_count      = 0U;
  uint8_t requested_action;
  uint8_t reset_imu;
  ImuLabCycle_t lab_mode;
  uint32_t lab_stop_ms = 0U;
  int32_t roll_deg100        = 0;
  int32_t pitch_deg100       = 0;
  int32_t yaw_deg100         = 0;
  int32_t roll_rate_dps100   = 0;
  int32_t pitch_rate_dps100  = 0;
  int32_t yaw_rate_dps100    = 0;

  memset(&navigation, 0, sizeof(navigation));

  taskENTER_CRITICAL();
  /* 相邻两类请求共享写入屏障，防止取出单槽命令到发布状态之间交叉进入。 */
  s_lab_writing = 1U;
  requested_action = s_attitude_action_request;
  s_attitude_action_request = 0U;
  reset_imu = s_experiment_imu_reset;
  s_experiment_imu_reset = 0U;
  taskEXIT_CRITICAL();
  if (reset_imu != 0U) {
    s_attitude_state.valid = 0U;
    s_attitude_state.motion_ref_valid = 0U;
  }
  if (requested_action != 0U) {
    (void)Px4Lite_AttitudeRequest(&s_attitude_state, (Px4Lite_AttitudeAction_t)requested_action, now_ms);
  }
  Px4Lite_AttitudeService(&s_attitude_state, now_ms);
  lab_mode = ImuLab_BeginCycle(now_ms, reset_imu, &lab_stop_ms);

  if (Px4Lite_CopyGnss(&gnss) == PX4LITE_OK) {
    /* 每个测量域独立判新鲜；GSV/GSA 或 RMC 不得替 GGA 坐标续期。 */
    if (((gnss.valid_mask & PX4LITE_GNSS_VALID_POSITION) != 0U) &&
        (Px4Lite_ElapsedMs(now_ms, gnss.position_update_ms) <= PX4LITE_GNSS_MAX_AGE_MS)) {
      navigation.latitude_e7 = gnss.latitude_e7; navigation.longitude_e7 = gnss.longitude_e7;
      navigation.hdop_x100 = gnss.hdop_x100; navigation.satellites_used = gnss.satellites_used;
      navigation.gnss_fix_type = Px4Lite_GnssFixLevel(&gnss, now_ms, PX4LITE_GNSS_MAX_AGE_MS);
      navigation.navigation_quality = gnss.header.quality;
      navigation.valid_mask |= PX4LITE_NAV_VALID_POSITION;
    }
    if (((gnss.valid_mask & PX4LITE_GNSS_VALID_VELOCITY) != 0U) &&
        (Px4Lite_ElapsedMs(now_ms, gnss.velocity_update_ms) <= PX4LITE_GNSS_MAX_AGE_MS)) {
      float course_rad = (float)gnss.heading_deg100 * (3.14159265358979323846f / 18000.0f);
      float speed_cms = (float)gnss.ground_speed_cms;
      navigation.velocity_north_cms = (int32_t)(speed_cms * cosf(course_rad));
      navigation.velocity_east_cms = (int32_t)(speed_cms * sinf(course_rad));
      navigation.valid_mask |= PX4LITE_NAV_VALID_VELOCITY;
    }
    if (((gnss.valid_mask & PX4LITE_GNSS_VALID_TIME) != 0U) &&
        (Px4Lite_ElapsedMs(now_ms, gnss.time_update_ms) <= PX4LITE_GNSS_MAX_AGE_MS)) {
      navigation.gnss_utc_sec = gnss.utc_sec; navigation.gnss_utc_date = gnss.utc_date;
      navigation.valid_mask |= PX4LITE_NAV_VALID_TIME;
    }
    if (((gnss.valid_mask & PX4LITE_GNSS_VALID_ALTITUDE) != 0U) &&
        (Px4Lite_ElapsedMs(now_ms, gnss.altitude_update_ms) <= PX4LITE_GNSS_MAX_AGE_MS)) {
      navigation.fused_altitude_mm = gnss.altitude_mm;
      navigation.valid_mask |= PX4LITE_NAV_VALID_ALTITUDE;
    }
    if ((navigation.valid_mask & PX4LITE_NAV_VALID_POSITION) == 0U) { navigation.header.flags |= PX4LITE_DATA_DEGRADED; }
    navigation.header.sample_time_ms = gnss.header.sample_time_ms;
    if (gnss.header.sequence != last_gnss_sequence) {
      last_gnss_sequence = gnss.header.sequence;
      publish_navigation = 1U;
    }
  }

  while ((imu_pop_count < 8U) && (Px4Lite_PopImu(&imu) == PX4LITE_OK)) {
    imu_pop_count++;
    if ((imu.header.valid != 0U) && (Px4Lite_IsFresh(&imu.header, now_ms, PX4LITE_IMU_MAX_AGE_MS) != 0U) && (Px4Lite_AttitudeUpdate(&s_attitude_state, &imu, &roll_deg100, &pitch_deg100, &yaw_deg100) == PX4LITE_OK)) {
      attitude_updated                 = 1U;
      if (lab_mode != LAB_SKIP && !reset_imu) {
        if ((lab_mode == LAB_STOP_AT_TIME || lab_mode == LAB_RECORD_STOP_AT_TIME) &&
            (int32_t)(imu.header.sample_time_ms - lab_stop_ms) > 0) {
          ImuLab_StopAt(lab_mode, lab_stop_ms);
          lab_mode = LAB_FEED;
        }
        Px4Lite_ImuLabPush(&s_lab_measurement, &imu, &s_attitude_state);
      }
      roll_rate_dps100                 = imu.gyro_mdps[0] / 10;
      pitch_rate_dps100                = imu.gyro_mdps[1] / 10;
      yaw_rate_dps100                  = imu.gyro_mdps[2] / 10;
      navigation.header.sample_time_ms = imu.header.sample_time_ms;
    }
  }

  if (imu_pop_count < 8U) {
    if (lab_mode == LAB_STOP_AT_TIME || lab_mode == LAB_RECORD_STOP_AT_TIME) { ImuLab_StopAt(lab_mode, lab_stop_ms); }
    Px4Lite_ImuLabService(&s_lab_measurement, now_ms, 0U);
  }
  /* 按实际采集状态保护整段延时、统计和记录。已完成的 Hold 是独立副本。 */
  s_attitude_state.operation.bias_locked = (uint8_t)(s_lab_measurement.latch_pending ||
      s_lab_measurement.phase == IMULAB_WAIT || s_lab_measurement.phase == IMULAB_RUNNING ||
      s_lab_measurement.record_phase == IMULAB_WAIT || s_lab_measurement.record_phase == IMULAB_RUNNING);
  if (attitude_updated && !reset_imu && !s_attitude_state.auto_attempted) {
    Px4Lite_AttitudeStartAuto(&s_attitude_state, now_ms);
  }
  Px4Lite_AttitudeService(&s_attitude_state, now_ms);
  taskENTER_CRITICAL();
  s_lab_writing = 0U;
  /* 新请求可能在本周期处理中到达；留到下一周期消费，不能用旧阶段覆盖 REQUESTED。 */
  if (s_attitude_action_request == 0U) { s_attitude_status = s_attitude_state.operation; }
  taskEXIT_CRITICAL();

  if (attitude_updated != 0U) {
    s_navigation_attitude_cache[0] = roll_deg100; s_navigation_attitude_cache[1] = pitch_deg100;
    s_navigation_attitude_cache[2] = yaw_deg100; s_navigation_attitude_cache[3] = roll_rate_dps100;
    s_navigation_attitude_cache[4] = pitch_rate_dps100; s_navigation_attitude_cache[5] = yaw_rate_dps100;
    publish_navigation = 1U;
  }
  /* 周期间短暂没有新 FIFO 样本时保留最近新鲜姿态；到期则按字段变化发布撤销。 */
  if ((s_attitude_state.valid != 0U) &&
      (Px4Lite_ElapsedMs(now_ms, s_attitude_state.last_sample_time_ms) <= PX4LITE_IMU_MAX_AGE_MS)) {
    if ((navigation.valid_mask == 0U) ||
        (Px4Lite_ElapsedMs(now_ms, s_attitude_state.last_sample_time_ms) < Px4Lite_ElapsedMs(now_ms, navigation.header.sample_time_ms))) {
      navigation.header.sample_time_ms = s_attitude_state.last_sample_time_ms;
    }
    navigation.attitude_update_ms = s_attitude_state.last_sample_time_ms;
    navigation.roll_deg100 = s_navigation_attitude_cache[0]; navigation.pitch_deg100 = s_navigation_attitude_cache[1];
    navigation.yaw_deg100 = s_navigation_attitude_cache[2]; navigation.roll_rate_dps100 = s_navigation_attitude_cache[3];
    navigation.pitch_rate_dps100 = s_navigation_attitude_cache[4]; navigation.yaw_rate_dps100 = s_navigation_attitude_cache[5];
    navigation.valid_mask |= PX4LITE_NAV_VALID_ATTITUDE | PX4LITE_NAV_VALID_YAW_REL;
    navigation.header.flags |= PX4LITE_DATA_FILTERED;
  }

  if (navigation.valid_mask != s_navigation_last_valid_mask || navigation.gnss_fix_type != s_navigation_last_fix) { publish_navigation = 1U; }
  if (publish_navigation == 0U) { return; }
  s_navigation_last_valid_mask = navigation.valid_mask;
  s_navigation_last_fix = navigation.gnss_fix_type;
  /* 零时刻有效，发布失效字段时也不得伪造新的测量时间。 */
  navigation.header.publish_time_ms = now_ms;
  navigation.header.sequence        = ++s_navigation_sequence;
  navigation.header.device_id       = 0x0100U;
  navigation.header.valid           = 1U;
  navigation.header.flags |= PX4LITE_DATA_VALID;

  Px4Lite_PublishNavigation(&navigation);
}

/**
 * @brief 初始化健康服务的连接提示基线；重复调用不改变设备状态或恢复策略。
 */
Px4Lite_Result_t Px4Lite_HealthInit(void)
{
  Px4Lite_ConnectionFeedbackReset(Px4Lite_PlatformGetMs());
  return PX4LITE_OK;
}

/**
 * @brief 评估模块超时并发布一致的系统健康快照。
 * @note 可选连接观察在原发布后只登记声光事件，不增加设备I/O或改写原状态策略。
 */
void Px4Lite_HealthRun(uint32_t now_ms)
{
  Px4Lite_SystemHealth_t health;
  Px4Lite_ModuleStatus_t status[PX4LITE_MODULE_COUNT];
  Px4Lite_FifoStats_t imu_stats;
  Px4Lite_State_t imu_state;
  Px4Lite_State_t baro_state;
  Px4Lite_State_t battery_state;
  Px4Lite_State_t lora_state;
  Px4Lite_State_t display_state;
  Px4Lite_State_t fiveg_state;
  uint32_t i;
  uint32_t imu_last_rx_ms;
  uint32_t imu_start_ms;
  uint32_t baro_last_rx_ms;
  uint32_t baro_start_ms;
  uint32_t battery_last_rx_ms;
  uint32_t lora_last_valid_ms;
  uint32_t display_last_valid_ms;
  uint32_t fiveg_last_rx_ms;
  uint32_t status_version;

  taskENTER_CRITICAL();
#if PX4LITE_ENABLE_GNSS
  {
    const Px4Lite_ModuleStatus_t *gnss = &s_status[PX4LITE_MODULE_GNSS];
    /* sensor可在Health运行中抢占。读取最后收数与写入OFFLINE须在同一状态临界区。 */
    uint8_t has_rx = (uint8_t)(gnss->last_rx_ms != 0U || gnss->state == PX4LITE_STATE_ONLINE ||
                               gnss->state == PX4LITE_STATE_DEGRADED);
    uint32_t start_ms = (s_experiment_restarted & MODULE_BIT(PX4LITE_MODULE_GNSS)) != 0U ? gnss->state_since_ms : s_start_ms;
    uint32_t elapsed = Px4Lite_ElapsedMs(now_ms, has_rx ? gnss->last_rx_ms : start_ms);
    uint32_t limit = has_rx ? PX4LITE_GNSS_OFFLINE_MS : PX4LITE_GNSS_INSERT_CHECK_MS;
    uint8_t fast = s_gnss_link.fast;
    uint32_t byte_age = Px4Lite_ElapsedMs(now_ms, s_gnss_link.last_byte_ms);
    /* 有效协议帧和串口电气活动分开计时。坏帧不能给健康、定位或授时续期。
       已离线后继续复核字节静默，保证最后一帧损坏再拔出也能由黄转红。 */
    if (fast) { limit = PX4LITE_GNSS_FAST_OFFLINE_MS; }
    if (gnss->state != PX4LITE_STATE_DISABLED && gnss->state != PX4LITE_STATE_FAILED &&
        (gnss->state == PX4LITE_STATE_OFFLINE || (fast ? elapsed >= limit : elapsed > limit))) {
      uint8_t raw_active = (uint8_t)(s_gnss_link.byte_seen && (fast ? byte_age < limit : byte_age <= limit));
      Px4Lite_SetStatusLocked(PX4LITE_MODULE_GNSS, PX4LITE_STATE_OFFLINE,
                              raw_active ? PX4LITE_FAULT_SENSOR_INVALID : PX4LITE_FAULT_SENSOR_OFFLINE, now_ms);
    }
  }
#endif
  imu_last_rx_ms        = s_status[PX4LITE_MODULE_IMU].last_rx_ms;
  imu_state             = s_status[PX4LITE_MODULE_IMU].state;
  imu_start_ms          = ((s_experiment_restarted & MODULE_BIT(PX4LITE_MODULE_IMU)) != 0U) ? s_status[PX4LITE_MODULE_IMU].state_since_ms : s_start_ms;
  baro_last_rx_ms       = s_status[PX4LITE_MODULE_BARO].last_rx_ms;
  baro_state            = s_status[PX4LITE_MODULE_BARO].state;
  baro_start_ms         = ((s_experiment_restarted & MODULE_BIT(PX4LITE_MODULE_BARO)) != 0U) ? s_status[PX4LITE_MODULE_BARO].state_since_ms : s_start_ms;
  battery_last_rx_ms    = s_status[PX4LITE_MODULE_BATTERY].last_rx_ms;
  battery_state         = s_status[PX4LITE_MODULE_BATTERY].state;
  lora_last_valid_ms    = s_status[PX4LITE_MODULE_LORA].last_valid_ms;
  lora_state            = s_status[PX4LITE_MODULE_LORA].state;
  display_last_valid_ms = s_status[PX4LITE_MODULE_DISPLAY].last_valid_ms;
  display_state         = s_status[PX4LITE_MODULE_DISPLAY].state;
  fiveg_last_rx_ms      = s_status[PX4LITE_MODULE_5G].last_rx_ms;
  fiveg_state           = s_status[PX4LITE_MODULE_5G].state;
  taskEXIT_CRITICAL();

#if PX4LITE_ENABLE_IMU
  if ((imu_state != PX4LITE_STATE_DISABLED) && (imu_state != PX4LITE_STATE_FAILED) && (Px4Lite_ElapsedMs(now_ms, imu_last_rx_ms) > PX4LITE_IMU_OFFLINE_MS)) {
    if ((imu_last_rx_ms != 0U) || (Px4Lite_ElapsedMs(now_ms, imu_start_ms) > PX4LITE_IMU_STARTUP_GRACE_MS)) { Px4Lite_SetStatus(PX4LITE_MODULE_IMU, PX4LITE_STATE_OFFLINE, PX4LITE_FAULT_SENSOR_OFFLINE, now_ms); }
  }
#else
  (void)imu_state;
  (void)imu_last_rx_ms;
  (void)imu_start_ms;
#endif

#if PX4LITE_ENABLE_BARO
  if ((baro_state != PX4LITE_STATE_DISABLED) && (baro_state != PX4LITE_STATE_FAILED) && (Px4Lite_ElapsedMs(now_ms, baro_last_rx_ms) > PX4LITE_BARO_OFFLINE_MS)) {
    if ((baro_last_rx_ms != 0U) || (Px4Lite_ElapsedMs(now_ms, baro_start_ms) > PX4LITE_BARO_STARTUP_GRACE_MS)) { Px4Lite_SetStatus(PX4LITE_MODULE_BARO, PX4LITE_STATE_OFFLINE, PX4LITE_FAULT_SENSOR_OFFLINE, now_ms); }
  }
#else
  (void)baro_state;
  (void)baro_last_rx_ms;
  (void)baro_start_ms;
#endif

#if PX4LITE_ENABLE_BATTERY
  if ((battery_state != PX4LITE_STATE_FAILED) && (Px4Lite_ElapsedMs(now_ms, battery_last_rx_ms) > PX4LITE_BATTERY_OFFLINE_MS)) {
    /* 已在线/降级证明曾收到样本；0 ms 是合法首样本时间，不能退回无样本启动宽限。 */
    if ((battery_last_rx_ms != 0U) || (battery_state == PX4LITE_STATE_ONLINE) ||
        (battery_state == PX4LITE_STATE_DEGRADED) ||
        (Px4Lite_ElapsedMs(now_ms, s_start_ms) > PX4LITE_BATTERY_STARTUP_GRACE_MS)) {
      Px4Lite_SetStatus(PX4LITE_MODULE_BATTERY, PX4LITE_STATE_OFFLINE, PX4LITE_FAULT_SENSOR_OFFLINE, now_ms);
    }
  }
#else
  (void)battery_state;
  (void)battery_last_rx_ms;
#endif

#if PX4LITE_ENABLE_5G
  if ((fiveg_state != PX4LITE_STATE_FAILED) &&
      (((fiveg_last_rx_ms == 0U) && (Px4Lite_ElapsedMs(now_ms, s_start_ms) > PX4LITE_5G_STARTUP_GRACE_MS)) ||
       ((fiveg_last_rx_ms != 0U) && (Px4Lite_ElapsedMs(now_ms, fiveg_last_rx_ms) > PX4LITE_5G_HEARTBEAT_TIMEOUT_MS)))) {
    /* RPICELL 断流只说明树莓派侧网络状态不可知，与 USART6 遥测出口无关：只置 5G 显示状态。 */
    Px4Lite_SetExternalModuleState(PX4LITE_MODULE_5G, PX4LITE_STATE_OFFLINE, PX4LITE_FAULT_COMM_TIMEOUT, now_ms);
  }
#else
  (void)fiveg_state;
  (void)fiveg_last_rx_ms;
#endif

#if PX4LITE_ENABLE_LORA
  /*
   * LoRa 状态由 comm 任务按本机模块插电在位二态发布：
   * 未接入/未上电=FAILED(红)，已接入并上电=ONLINE(绿)。
   * Health 不再按远端链路或数据超时下调 LoRa 状态。
   */
  (void)lora_state;
  (void)lora_last_valid_ms;
#else
  (void)lora_state;
  (void)lora_last_valid_ms;
#endif

#if PX4LITE_ENABLE_DISPLAY
  if ((display_state != PX4LITE_STATE_FAILED) && (Px4Lite_ElapsedMs(now_ms, display_last_valid_ms) > PX4LITE_DISPLAY_OFFLINE_MS)) {
    if ((display_last_valid_ms != 0U) || (Px4Lite_ElapsedMs(now_ms, s_start_ms) > PX4LITE_DISPLAY_STARTUP_GRACE_MS)) { Px4Lite_SetStatus(PX4LITE_MODULE_DISPLAY, PX4LITE_STATE_OFFLINE, PX4LITE_FAULT_DISPLAY_OFFLINE, now_ms); }
  }
#else
  (void)display_state;
  (void)display_last_valid_ms;
#endif

  Px4Lite_TimeRun(now_ms);
  Px4Lite_RecoveryMonitorRun(now_ms);

  memset(&health, 0, sizeof(health));
  health.header.sample_time_ms  = now_ms;
  health.header.publish_time_ms = now_ms;
  health.header.sequence        = ++s_health_sequence;
  health.header.device_id       = 0x0101U;
  health.header.valid           = 1U;
  health.header.flags           = PX4LITE_DATA_VALID;

  if (Px4Lite_CopyModuleStatuses(status, PX4LITE_MODULE_COUNT, &status_version) != PX4LITE_OK) { return; }

  for (i = 0U; i < (uint32_t)PX4LITE_MODULE_COUNT; ++i) {
    health.module_state[i] = status[i].state;
    if (status[i].state == PX4LITE_STATE_FAILED) {
      health.blocking_fault_mask |= (1UL << i);
    } else if ((status[i].state == PX4LITE_STATE_DEGRADED) || (status[i].state == PX4LITE_STATE_OFFLINE)) {
      health.warning_fault_mask |= (1UL << i);
    } else if ((status[i].state == PX4LITE_STATE_UNINITIALIZED) || (status[i].state == PX4LITE_STATE_STARTING)) {
      health.not_ready_mask |= (1UL << i);
    }
  }
  health.status_version = status_version;
  Px4Lite_GetImuStats(&imu_stats);
  health.imu_fifo_peak     = imu_stats.peak;
  health.imu_fifo_overflow = imu_stats.overflow_count;

  Px4Lite_AlarmUpdateFromStatuses(status, (uint16_t)PX4LITE_MODULE_COUNT, now_ms);

  Px4Lite_PublishHealth(&health);
  Px4Lite_ConnectionFeedbackObserve(status, now_ms);
  /* HealthTask 在本轮工作完成、心跳更新后统一执行 watchdog 门控。 */
}

/**
 * @brief 在 Framework 同步保护下复制单个模块状态。
 */
Px4Lite_Result_t Px4Lite_GetModuleStatus(Px4Lite_ModuleId_t module_id, Px4Lite_ModuleStatus_t *status)
{
  if ((status == 0) || ((uint32_t)module_id >= (uint32_t)PX4LITE_MODULE_COUNT)) { return PX4LITE_INVALID_PARAM; }

  taskENTER_CRITICAL();
  *status = s_status[module_id];
  taskEXIT_CRITICAL();
  return PX4LITE_OK;
}

/**
 * @brief 复制版本一致的模块状态数组。
 */
Px4Lite_Result_t Px4Lite_CopyModuleStatuses(Px4Lite_ModuleStatus_t *status, uint16_t count, uint32_t *version)
{
  uint32_t version_before;
  uint32_t version_after;
  uint32_t attempt;
  uint16_t i;

  if ((status == 0) || (count < (uint16_t)PX4LITE_MODULE_COUNT)) { return PX4LITE_INVALID_PARAM; }

  for (attempt = 0U; attempt < 3U; ++attempt) {
    version_before = Px4Lite_GetStatusVersion();
    for (i = 0U; i < (uint16_t)PX4LITE_MODULE_COUNT; ++i) {
      taskENTER_CRITICAL();
      status[i] = s_status[i];
      taskEXIT_CRITICAL();
    }
    version_after = Px4Lite_GetStatusVersion();
    if (version_before == version_after) {
      if (version != 0) { *version = version_after; }
      return PX4LITE_OK;
    }
  }

  return PX4LITE_BUSY;
}

/**
 * @brief 返回当前模块状态版本号。
 */
uint32_t Px4Lite_GetStatusVersion(void)
{
  uint32_t version;

  taskENTER_CRITICAL();
  version = s_status_version;
  taskEXIT_CRITICAL();
  return version;
}

/**
 * @brief 允许外部服务适配器更新对应 Framework 模块状态。
 */
void Px4Lite_SetExternalModuleState(Px4Lite_ModuleId_t module_id, Px4Lite_State_t state, uint16_t fault_code, uint32_t now_ms)
{
  if ((uint32_t)module_id >= (uint32_t)PX4LITE_MODULE_COUNT) { return; }

  taskENTER_CRITICAL();
  s_status[module_id].last_rx_ms = now_ms;
  if (state == PX4LITE_STATE_ONLINE) {
    s_status[module_id].consecutive_errors = 0U;
    if (s_status[module_id].consecutive_valid < 65535U) { s_status[module_id].consecutive_valid++; }
  } else {
    s_status[module_id].consecutive_valid = 0U;
    if (s_status[module_id].consecutive_errors < 65535U) { s_status[module_id].consecutive_errors++; }
  }
  s_status_version++;
  taskEXIT_CRITICAL();

  /* 触摸故障独立恢复；服务者确认 LCD 仍正常刷新时，保持显示主体的有效心跳。 */
  if ((state == PX4LITE_STATE_ONLINE) ||
      ((module_id == PX4LITE_MODULE_DISPLAY) && (state == PX4LITE_STATE_DEGRADED) &&
       (fault_code == PX4LITE_FAULT_DISPLAY_TOUCH))) {
    taskENTER_CRITICAL();
    if (s_status[module_id].last_valid_ms != now_ms) {
      s_status[module_id].last_valid_ms = now_ms;
      s_status_version++;
    }
    taskEXIT_CRITICAL();
  }

  Px4Lite_SetStatus(module_id, state, fault_code, now_ms);
}

Px4Lite_Result_t Px4Lite_CommModulesInit(void)
{
  uint32_t now_ms = Px4Lite_PlatformGetMs();
  Px4Lite_Result_t result = PX4LITE_OK;

#if PX4LITE_ENABLE_LORA
  result = Px4Lite_LoRaInit();
  Px4Lite_RemoteTelemetryInit(now_ms);
  s_lora_link_reset_pending = 0U;
  if (result == PX4LITE_BUSY) { Px4Lite_LoRaRequestReinit(); }
#endif

#if PX4LITE_ENABLE_LORA || PX4LITE_ENABLE_RPI_MAVLINK
  {
    Px4Lite_Result_t tx_init_result;

  /*
   * MAVLink TX 同时持有 LoRa 与 RPi 出口调度状态。即使 LoRa 未启用或 E22 未插，
   * RPi USART6 仍必须独立初始化，不能隐式依赖 LoRa 模块描述符。
   */
    tx_init_result = Px4Lite_MavlinkTxInit(now_ms);
    if ((result == PX4LITE_OK) || (result == PX4LITE_BUSY)) {
      if (tx_init_result != PX4LITE_OK) { result = tx_init_result; }
    }
  }
#endif

#if PX4LITE_ENABLE_LORA
  Px4Lite_SetStatus(PX4LITE_MODULE_LORA,
                    ((result == PX4LITE_OK) || (result == PX4LITE_BUSY)) ? PX4LITE_STATE_STARTING : PX4LITE_STATE_FAILED,
                    ((result == PX4LITE_OK) || (result == PX4LITE_BUSY)) ? PX4LITE_FAULT_NONE : PX4LITE_FAULT_COMM_OFFLINE,
                    now_ms);
  return (result == PX4LITE_BUSY) ? PX4LITE_OK : result;
#else
  return result;
#endif
}

Px4Lite_Result_t Px4Lite_RemoteIdModuleInit(void)
{
#if PX4LITE_ENABLE_REMOTE_ID
  uint32_t now_ms;
  Px4Lite_Result_t result;

  now_ms = Px4Lite_PlatformGetMs();
  result = Px4Lite_RemoteIdInit();

  if (result == PX4LITE_OK) { result = Px4Lite_RemoteIdTxInit(now_ms); }
  s_remoteid_reinit_requested = 0U;
  s_remoteid_present_prev = 0xFFU;

  Px4Lite_SetStatus(PX4LITE_MODULE_REMOTE_ID, (result == PX4LITE_OK) ? PX4LITE_STATE_STARTING : PX4LITE_STATE_FAILED, (result == PX4LITE_OK) ? PX4LITE_FAULT_NONE : PX4LITE_FAULT_COMM_OFFLINE, now_ms);
  return result;
#else
  return PX4LITE_OK;
#endif
}

#if PX4LITE_ENABLE_REMOTE_ID
/**
 * @brief 在 comm 所属上下文执行 Remote ID 恢复请求，关闭模块时不参与编译。
 * @param[in] now_ms 当前真实毫秒时间。
 * @return 重新初始化结果；没有请求时返回 OK，不表示设备已经在线。
 */
static Px4Lite_Result_t Px4Lite_RemoteIdRunReinitIfRequested(uint32_t now_ms)
{
  Px4Lite_Result_t result;

  if (s_remoteid_reinit_requested == 0U) { return PX4LITE_OK; }

  s_remoteid_reinit_requested = 0U;
  Px4Lite_RemoteIdAbortTx();
  result = Px4Lite_RemoteIdInit();
  if (result == PX4LITE_OK) { result = Px4Lite_RemoteIdTxInit(now_ms); }

  Px4Lite_SetStatus(PX4LITE_MODULE_REMOTE_ID, (result == PX4LITE_OK) ? PX4LITE_STATE_STARTING : PX4LITE_STATE_FAILED, (result == PX4LITE_OK) ? PX4LITE_FAULT_NONE : PX4LITE_FAULT_COMM_OFFLINE, now_ms);
  return result;
}
#endif

#if PX4LITE_ENABLE_LORA
/** @brief Comm 在调用 LoRa 收发前执行本轮启停请求。 */
static void Px4Lite_LoRaApplyExperimentTransition(uint32_t now_ms)
{
  if (Px4Lite_ModuleExperimentTake(PX4LITE_MODULE_LORA) != 0U) {
    if (Px4Lite_ModuleExperimentEnabled(PX4LITE_MODULE_LORA) != 0U) {
      if (Px4Lite_LoRaInit() != PX4LITE_OK) { Px4Lite_LoRaRequestReinit(); }
    } else {
      const Px4Lite_LabRequest_t stop = { .operation = PX4LITE_LAB_STOP };
      Px4Lite_LoRaPause();
      Px4Lite_MavlinkSetTxEnabled(0U);
      Px4Lite_MavlinkRxResetLoRa();
      (void)Px4Lite_LoraLabRequest(&stop);
      Px4Lite_RemoteTelemetryResetLink(now_ms);
      s_lora_link_reset_pending = 1U;
    }
  }
}

/** @brief 按 LoRa 本机在位事实发布状态；统计暂存无需与 MAVLink 发送栈同时保留。 */
static void Px4Lite_LoRaPublishStatus(Px4Lite_Result_t result, uint32_t now_ms)
{
  Px4Lite_CommDebugInfo_t info;
  Px4Lite_State_t state;
  uint32_t peer_rx_ms;
  uint8_t lora_present;
  uint8_t lora_unavailable;

  memset(&info, 0, sizeof(info));
  Px4Lite_LoRaGetDebugInfo(&info);
  state = Px4Lite_LoRaGetState(now_ms);
  lora_present = Px4Lite_LoRaIsPresent();
  lora_unavailable = (((lora_present == 0U) || (state == PX4LITE_STATE_FAILED) || (state == PX4LITE_STATE_OFFLINE) || ((result != PX4LITE_OK) && (result != PX4LITE_BUSY))) ? 1U : 0U);
  peer_rx_ms = Px4Lite_MavlinkRxLastPeerMs();

  taskENTER_CRITICAL();
  s_status[PX4LITE_MODULE_LORA].last_rx_ms    = peer_rx_ms;
  s_status[PX4LITE_MODULE_LORA].error_count   = info.parse_error_count + info.send_error_count;
  s_status[PX4LITE_MODULE_LORA].drop_count    = info.rx_drop_count + info.rx_overflow_count + info.rx_sequence_lost_count;
  if ((state == PX4LITE_STATE_ONLINE) && ((result == PX4LITE_OK) || (result == PX4LITE_BUSY))) {
    s_status[PX4LITE_MODULE_LORA].last_valid_ms = now_ms;
  }
  taskEXIT_CRITICAL();

  /*
   * LoRa 灯色/通信状态按本机物理在位事实发布：本机硬件可用为 ONLINE(绿)，
   * E22 未供电、主动探测不在位或 AUX 长期不可用为 OFFLINE(红)。
   * 是否收到对端数据只进入统计与远端数据新鲜度，不影响本机 LoRa 灯。
   */
  if (lora_unavailable != 0U) {
    Px4Lite_MavlinkSetTxEnabled(0U);
    if (s_lora_link_reset_pending == 0U) {
      Px4Lite_RemoteTelemetryResetLink(now_ms);
      s_lora_link_reset_pending = 1U;
    }
    Px4Lite_SetStatus(PX4LITE_MODULE_LORA, PX4LITE_STATE_OFFLINE, PX4LITE_FAULT_COMM_OFFLINE, now_ms);
  } else if (state == PX4LITE_STATE_ONLINE) {
    if (s_lora_link_reset_pending != 0U) {
      Px4Lite_RemoteTelemetryResetLink(now_ms);
      Px4Lite_MavlinkSetTxEnabled(1U);
      s_lora_link_reset_pending = 0U;
    }
    Px4Lite_SetStatus(PX4LITE_MODULE_LORA, PX4LITE_STATE_ONLINE, PX4LITE_FAULT_NONE, now_ms);
  }
}
#endif

/**
 * @brief 执行既有通信服务并记录整轮经过时间。
 * @details 保持 UART6 协议和调度；计时包含同步发送及抢占，不代表 CPU 利用率。
 */
void Px4Lite_CommWorkRun(uint32_t now_ms)
{
  uint32_t work_started_us = Px4Lite_PlatformGetUs();
  Px4Lite_RuntimeReportComm(now_ms);
  Px4Lite_CaptureWorkRun();
#if PX4LITE_ENABLE_RPI_MAVLINK
  (void)Px4Lite_RpiMavlinkService(now_ms);
  (void)Px4Lite_MavlinkRxRunRpi(now_ms);
#endif
  Px4Lite_ModuleExperimentRunLocalOpens(now_ms);

#if PX4LITE_ENABLE_LORA
  Px4Lite_LoRaApplyExperimentTransition(now_ms);
  if (Px4Lite_ModuleExperimentEnabled(PX4LITE_MODULE_LORA) != 0U) {
    Px4Lite_Result_t result;
    Px4Lite_Result_t rx_result;
    Px4Lite_LoraLabBeforeService();
    result = Px4Lite_LoRaService(now_ms);
    Px4Lite_LoraLabRun(now_ms);
    rx_result = Px4Lite_MavlinkRxRun(now_ms);
    Px4Lite_RemoteDiscoveryRun(now_ms);
    if ((rx_result != PX4LITE_OK) && (rx_result != PX4LITE_IDLE) && (rx_result != PX4LITE_NOT_READY)) { result = rx_result; }
    if ((result == PX4LITE_OK) || (result == PX4LITE_BUSY)) {
      /* LoRa 正常半双工等待也应推进 TX 调度，由发送器复核 DMA 空闲。 */
      Px4Lite_Result_t tx_result = Px4Lite_LoraLabDispatch(now_ms);
      if ((tx_result != PX4LITE_OK) && (tx_result != PX4LITE_IDLE) && (tx_result != PX4LITE_NOT_READY) &&
          (tx_result != PX4LITE_STALE) && (tx_result != PX4LITE_BUSY)) { result = tx_result; }
    }
    Px4Lite_LoRaPublishStatus(result, now_ms);
  }
#endif

#if PX4LITE_ENABLE_RPI_MAVLINK
  /* RPi 出口独立于 LoRa；H1 响应由同一 CommTask 发送，不切换 USART6。 */
  (void)Px4Lite_MavlinkTxRunRpi(now_ms);
#endif

#if PX4LITE_ENABLE_REMOTE_ID
  /* BASIC_ID 仍用于树莓派身份，与 UART4/ESP32 广播服务独立。 */
  (void)Px4Lite_RemoteIdTxRunRpiIdentity(now_ms);
  if (Px4Lite_ModuleExperimentTake(PX4LITE_MODULE_REMOTE_ID) != 0U) {
    if (Px4Lite_ModuleExperimentEnabled(PX4LITE_MODULE_REMOTE_ID) != 0U) {
      (void)Px4Lite_RemoteIdModuleInit();
    } else {
      Px4Lite_RemoteIdAbortTx();
      s_remoteid_reinit_requested = 0U;
      s_remoteid_present_prev = 0xFFU;
    }
  }
  if (Px4Lite_ModuleExperimentEnabled(PX4LITE_MODULE_REMOTE_ID) != 0U) {
    /* 本机 ESP32(RemoteID)在位由 PC8 硬件电平判定：插着并上电(PC8 高)=ONLINE 绿，
       未插/未上电(PC8 低)=FAILED 红。RemoteID 为盲发通道，发送必"成功"，无法据此
       判断 ESP32 是否真的在，故灯色只按 PC8；在位时仍照常泵帧广播并自愈，发送结果不改灯色。 */
    uint8_t remoteid_present = Px4Lite_RemoteIdIsPresent();

    /* 热拔插边沿检测：插入(低→高)请求重初始化 UART4/DMA，保证 ESP32 重新插上后广播干净恢复；
       拔出(高→低)中止 TX 并清忙，避免继续往已断通道 DMA。首拍(prev=0xFF)不算边沿。
       插拔的正常/断开日志沿用消息日志既有 1.5s 去抖，此处不额外即时 push。 */
    if (s_remoteid_present_prev != 0xFFU) {
      if ((remoteid_present != 0U) && (s_remoteid_present_prev == 0U)) {
        s_remoteid_reinit_requested = 1U;
      } else if ((remoteid_present == 0U) && (s_remoteid_present_prev != 0U)) {
        Px4Lite_RemoteIdAbortTx();
      }
    }
    s_remoteid_present_prev = remoteid_present;

    if (remoteid_present == 0U) {
      Px4Lite_SetStatus(PX4LITE_MODULE_REMOTE_ID, PX4LITE_STATE_FAILED, PX4LITE_FAULT_COMM_OFFLINE, now_ms);
    } else {
      Px4Lite_RemoteIdTxStats_t remoteid_stats;

      if (Px4Lite_RemoteIdRunReinitIfRequested(now_ms) == PX4LITE_OK) {
        if (Px4Lite_RemoteIdIsReady() == 0U) {
          s_remoteid_reinit_requested = 1U;
          (void)Px4Lite_RemoteIdRunReinitIfRequested(now_ms);
        }
        (void)Px4Lite_RemoteIdTxRun(now_ms);
        memset(&remoteid_stats, 0, sizeof(remoteid_stats));
        Px4Lite_RemoteIdTxGetStats(&remoteid_stats);
        taskENTER_CRITICAL();
        s_status[PX4LITE_MODULE_REMOTE_ID].last_rx_ms    = remoteid_stats.last_success_ms;
        s_status[PX4LITE_MODULE_REMOTE_ID].last_valid_ms = remoteid_stats.last_success_ms;
        s_status[PX4LITE_MODULE_REMOTE_ID].error_count   = remoteid_stats.error_count;
        s_status[PX4LITE_MODULE_REMOTE_ID].drop_count    = remoteid_stats.busy_count;
        s_experiment_display.remote_id_submitted_count = remoteid_stats.heartbeat_count + remoteid_stats.basic_id_count +
            remoteid_stats.location_count + remoteid_stats.system_count + remoteid_stats.operator_id_count + remoteid_stats.self_id_count;
        taskEXIT_CRITICAL();
      }
      Px4Lite_SetStatus(PX4LITE_MODULE_REMOTE_ID, PX4LITE_STATE_ONLINE, PX4LITE_FAULT_NONE, now_ms);
    }
  }
#endif

#if !PX4LITE_ENABLE_LORA && !PX4LITE_ENABLE_REMOTE_ID && !PX4LITE_ENABLE_RPI_MAVLINK
  (void)now_ms;
#endif
  Px4Lite_RuntimeReportCommWork(Px4Lite_PlatformGetUs() - work_started_us);
}

void Px4Lite_GetCommDebugInfo(Px4Lite_CommDebugInfo_t *out)
{
  Px4Lite_MavlinkTxStats_t stats;

  if (out == 0) { return; }

  Px4Lite_LoRaGetDebugInfo(out);
  memset(&stats, 0, sizeof(stats));
  Px4Lite_MavlinkTxGetStats(&stats);
  out->mav_heartbeat_count       = stats.heartbeat_count;
  out->mav_gps_raw_count         = stats.gps_raw_count;
  out->mav_gnss_detail_count     = stats.gnss_detail_count;
  out->mav_attitude_count        = stats.attitude_count;
  out->mav_position_count        = stats.position_count;
  out->mav_sys_status_count      = stats.sys_status_count;
  out->mav_module_state_count    = stats.module_state_count;
  out->mav_battery_status_count  = stats.battery_status_count;
  out->mav_scaled_pressure_count = stats.scaled_pressure_count;
  out->mav_statustext_count      = stats.statustext_count;
  out->mav_command_count         = stats.command_count;
  out->mav_command_ack_tx_count  = stats.command_ack_tx_count;
  out->mav_command_ack_rx_count  = stats.command_ack_rx_count;
  out->mav_no_data_count         = stats.no_data_count;
  out->mav_stale_count           = stats.stale_count;
  out->mav_error_count           = stats.error_count;
  out->mav_last_tx_msg_id        = stats.last_message_id;
}

Px4Lite_Result_t Px4Lite_CopyCommRxFrame(Px4Lite_CommRxFrame_t *out)
{
  return Px4Lite_LoRaCopyRxFrame(out);
}
