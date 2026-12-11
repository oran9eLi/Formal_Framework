/**
 * @file px4lite_modules.h
 * @brief Framework 传感器、估计器、通信、健康和模块状态服务接口。
 *
 * @details
 * 本文件暴露 Framework 固定周期任务调用的服务函数。普通传感器由 `sensor`
 * 任务统一采集；Health 独占 OFFLINE/FAILED 判定；Business 和 Display 只能通过
 * 应用 API 消费快照。
 */

#ifndef PX4LITE_MODULES_H
#define PX4LITE_MODULES_H

#include "px4lite_types.h"

/** @brief 最近一轮动力输入的检测结果，独立于电压/电流显示有效位。 */
typedef enum {
  PX4LITE_DRIVE_POWER_UNKNOWN, PX4LITE_DRIVE_POWER_OFF, PX4LITE_DRIVE_POWER_ON, PX4LITE_DRIVE_POWER_FAULT
} Px4Lite_DrivePowerState_t;

/** @brief 动力输入事实由 Sensor 发布，供 Control 只读复制。 */
typedef struct {
  uint32_t measured_ms;            /**< 最近一次已完成的检测时刻，单位 ms。 */
  uint32_t voltage_mv;             /**< 指示 ON 时有效的动力电压，单位 mV。 */
  Px4Lite_DrivePowerState_t state; /**< 输入状态；OFF 来自明确的未接入结果。 */
  uint8_t pending;                 /**< 新一轮采样进行中，已完成的结果及时间戳仍可读取。 */
} Px4Lite_DrivePowerSample_t;

/** @brief 复制动力输入检测结果，测量本身由 Sensor 任务完成。 */
void Px4Lite_CopyDrivePowerSample(Px4Lite_DrivePowerSample_t *out);
#include "px4lite_attitude.h"
#include "px4lite_imu_lab.h"

/**
 * @brief 复位 Framework 模块状态、统计计数、启动时间和附加连接提示基线。
 *
 * @return 初始化结果。
 */
Px4Lite_Result_t Px4Lite_ModulesInit(void);

/** @brief 显示任务使用的实验开关与远程选页快照。 */
typedef struct {
  uint32_t disabled_mask;             /**< bit 为模块编号，置位表示服务关闭。 */
  uint32_t page_sequence;             /**< 已回执的开启请求流水号，0 表示尚无切屏请求。 */
  uint32_t remote_id_submitted_count; /**< 本轮 UART4 初始化后的成功提交总数。 */
  Px4Lite_ModuleId_t page_module;      /**< 最近一次开启请求对应的模块。 */
} Px4Lite_ModuleExperimentDisplay_t;

/** @brief 由 Comm 登记服务启停，硬件操作由原所有者执行。远端请求须先预留 ACK 空间。 */
Px4Lite_Result_t Px4Lite_ModuleExperimentRequest(Px4Lite_ModuleId_t id, uint8_t enabled, uint32_t now_ms);

/** @brief 提交本地重新开启请求；OK 表示已登记或已经开启，模块状态以快照为准。 */
Px4Lite_Result_t Px4Lite_ModuleExperimentRequestLocalOpen(Px4Lite_ModuleId_t id);

/** @brief 受理 ACK 经 UART6 成功发送后，安排声光提示，并在开启时发布切屏请求。 */
void Px4Lite_ModuleExperimentAck(Px4Lite_ModuleId_t id, uint8_t enabled);

/** @brief 复制供 Business 消费的一致开关和页面快照。 */
void Px4Lite_ModuleExperimentCopyDisplay(Px4Lite_ModuleExperimentDisplay_t *out);

/** @brief 查询已接受的运行期开关，供对应服务及上报路径检查。 */
uint8_t Px4Lite_ModuleExperimentEnabled(Px4Lite_ModuleId_t id);

/**
 * @brief 初始化 GNSS 模块并发布初始状态。
 *
 * @return 初始化结果。
 */
Px4Lite_Result_t Px4Lite_GnssModuleInit(void);

/**
 * @brief 初始化 IMU 模块并发布初始状态。
 *
 * @return 初始化结果。
 */
Px4Lite_Result_t Px4Lite_ImuModuleInit(void);

/**
 * @brief 初始化气压计模块并发布初始状态。
 *
 * @return 初始化结果。
 */
Px4Lite_Result_t Px4Lite_BaroModuleInit(void);

/**
 * @brief 初始化电源/电池模块并发布初始状态。
 *
 * @return 初始化结果。
 */
Px4Lite_Result_t Px4Lite_BatteryModuleInit(void);

/**
 * @brief 初始化告警模块。
 *
 * @return 初始化结果。
 */
Px4Lite_Result_t Px4Lite_AlarmModuleInit(void);

/**
 * @brief 请求 GNSS 模块恢复。
 *
 * @return 请求结果。
 *
 * @note recovery 回调只置位请求标志，不执行 UART/I2C/SPI 等总线 I/O。
 */
Px4Lite_Result_t Px4Lite_GnssRecover(void);

/**
 * @brief 请求 IMU 模块恢复。
 *
 * @return 请求结果。
 */
Px4Lite_Result_t Px4Lite_ImuRecover(void);

/**
 * @brief 请求气压计模块恢复。
 *
 * @return 请求结果。
 */
Px4Lite_Result_t Px4Lite_BaroRecover(void);

/**
 * @brief 请求电源/电池模块恢复。
 *
 * @return 请求结果。
 */
Px4Lite_Result_t Px4Lite_BatteryRecover(void);

/**
 * @brief 请求 LoRa 模块恢复。
 *
 * @return 请求结果。
 */
Px4Lite_Result_t Px4Lite_LoraRecover(void);

/**
 * @brief 执行一次非阻塞传感器采集和 Framework 发布周期。
 *
 * @param[in] now_ms 当前 sensor 周期时间，单位：ms。
 *
 * @note 本函数由 `sensor` 任务以 10 ms 周期调用，是普通传感器唯一硬件采集入口。
 */
void Px4Lite_SensorWorkRun(uint32_t now_ms);

/**
 * @brief 初始化估计器模块状态。
 *
 * @return 初始化结果。
 */
Px4Lite_Result_t Px4Lite_EstimatorInit(void);

/**
 * @brief 执行一次估计器周期，将新鲜测量转换为导航快照。
 *
 * @param[in] now_ms 当前 estimator 周期时间，单位：ms。
 *
 * @note 当前负责 GNSS/IMU/Baro 到 Navigation 的基础融合、IMU 启动零偏标定和质量过滤。
 */
void Px4Lite_EstimatorRun(uint32_t now_ms);

/**
 * @brief 兼容旧接口名：请求本机屏幕相对归零，不改变控制使用的测量姿态。
 *
 * @note 仅置位请求标志，下一次 Px4Lite_EstimatorRun 消费，线程安全。
 */
Px4Lite_Result_t Px4Lite_RequestAttitudeLevelCalibration(void);
/** @brief 请求主动校准/相对归零/恢复；OK 仅表示已排队，完成结果由状态快照提供。 */
Px4Lite_Result_t Px4Lite_RequestAttitudeAction(Px4Lite_AttitudeAction_t action);
/** @brief 复制估计任务发布的操作状态；无测量时仍可查看失败和进度。 */
Px4Lite_Result_t Px4Lite_CopyAttitudeStatus(Px4Lite_AttitudeStatus_t *out);
/** @brief 排队本机 IMU 教学命令；估计任务独占测量工作区。 */
Px4Lite_Result_t Px4Lite_RequestImuLab(const Px4Lite_ImuLabRequest_t *request);
/** @brief 获取选定数据组、实时或锁存帧和统计状态，now_ms 为开机毫秒。 */
Px4Lite_Result_t Px4Lite_CopyImuLab(uint8_t group, Px4Lite_ImuLabView_t *out, uint32_t now_ms);
/** @brief 从本机记录复制一帧，index 从 0 开始。 */
Px4Lite_Result_t Px4Lite_CopyImuRecord(uint8_t index, Px4Lite_ImuLabFrame_t *out);

/**
 * @brief 初始化 LoRa/comm 模块和 MAVLink 发送器。
 *
 * @return 初始化结果。
 */
Px4Lite_Result_t Px4Lite_CommModulesInit(void);

/**
 * @brief 初始化 ESP32-S3 RemoteID 模块和 MAVLink/OpenDroneID 发送器。
 *
 * @return 初始化结果。
 */
Px4Lite_Result_t Px4Lite_RemoteIdModuleInit(void);

/**
 * @brief 请求 RemoteID 模块在 comm task 中重新初始化本地 UART4/DMA 发送通道。
 *
 * @return 请求提交结果。
 *
 * @note 该函数供 registry recovery 调用，只置位请求标志，不在 Health task 中执行 HAL I/O。
 */
Px4Lite_Result_t Px4Lite_RemoteIdRecover(void);

/**
 * @brief 执行一次非阻塞通信周期。
 *
 * @param[in] now_ms 当前 comm 周期时间，单位：ms。
 *
 * @note 本函数处理 LoRa RX 解析和 MAVLink TX 调度，单周期最多提交有限工作。
 */
void Px4Lite_CommWorkRun(uint32_t now_ms);

/**
 * @brief 复制聚合后的 LoRa 和 MAVLink 发送诊断统计。
 *
 * @param[out] out 输出缓冲区，不能为 NULL。
 */
void Px4Lite_GetCommDebugInfo(Px4Lite_CommDebugInfo_t *out);

/**
 * @brief 复制最近一帧通信接收数据。
 * @param[out] out 输出缓冲区，不能为 NULL。
 * @return 复制结果。
 */
Px4Lite_Result_t Px4Lite_CopyCommRxFrame(Px4Lite_CommRxFrame_t *out);

/**
 * @brief 初始化健康监控服务。
 *
 * @return 初始化结果。
 * @note 重建附加连接声光的静默基线与启动窗口，不修改模块状态、超时或恢复策略。
 */
Px4Lite_Result_t Px4Lite_HealthInit(void);

/**
 * @brief 执行一次健康监控周期并发布系统健康快照。
 *
 * @param[in] now_ms 当前 health 周期时间，单位：ms。
 *
 * @note Health task 统一负责模块超时、OFFLINE/FAILED 判定和 watchdog 喂狗门控。
 *       可选连接观察只读取同轮快照登记声光事件，不在Health驱动硬件或改变状态策略。
 */
void Px4Lite_HealthRun(uint32_t now_ms);

/**
 * @brief 在 Framework 同步保护下复制单个模块状态。
 *
 * @param[in] module_id 模块编号。
 * @param[out] status 输出缓冲区，不能为 NULL。
 *
 * @return 复制结果。
 */
Px4Lite_Result_t Px4Lite_GetModuleStatus(Px4Lite_ModuleId_t module_id, Px4Lite_ModuleStatus_t *status);

/**
 * @brief 复制模块状态数组和对应版本号。
 *
 * @param[out] status 输出数组，不能为 NULL。
 * @param[in] count 输出数组容量，应不小于 `PX4LITE_MODULE_COUNT`。
 * @param[out] version 状态版本号输出，不能为 NULL。
 *
 * @return 复制结果。
 *
 * @note 调用方可结合 `Px4Lite_GetStatusVersion()` 做版本一致性确认。
 */
Px4Lite_Result_t Px4Lite_CopyModuleStatuses(Px4Lite_ModuleStatus_t *status, uint16_t count, uint32_t *version);

/**
 * @brief 获取当前模块状态版本号。
 *
 * @return 当前状态版本号。
 */
uint32_t Px4Lite_GetStatusVersion(void);

/**
 * @brief 允许外部服务适配器更新对应 Framework 模块状态。
 *
 * @param[in] module_id 模块编号。
 * @param[in] state 新的公开状态。
 * @param[in] fault_code 故障码，0 表示无故障。
 * @param[in] now_ms 当前系统毫秒时间。
 *
 * @note 该接口用于 Display/Storage 等外部服务汇报状态，不应用于绕过 Health 策略。
 */
void Px4Lite_SetExternalModuleState(Px4Lite_ModuleId_t module_id, Px4Lite_State_t state, uint16_t fault_code, uint32_t now_ms);

#endif
