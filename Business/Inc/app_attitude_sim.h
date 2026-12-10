/**
 * @file app_attitude_sim.h
 * @brief 本机单轴姿态仿真的设置、运行和结果读取接口。
 * @details 仅由 Business 显示任务调用，不接收硬件测量或发布实机控制命令。
 */
#ifndef APP_ATTITUDE_SIM_H
#define APP_ATTITUDE_SIM_H

#include <stdint.h>

/** @brief 支持的控制器组合，增益按仿真模型标定。 */
typedef enum { APP_SIM_P, APP_SIM_PD, APP_SIM_PID, APP_SIM_CONTROLLER_COUNT } App_SimController_t;
/** @brief 可独立选择的外部扰动形状。 */
typedef enum { APP_SIM_CALM, APP_SIM_PULSE, APP_SIM_STEADY, APP_SIM_DISTURBANCE_COUNT } App_SimDisturbance_t;
/** @brief 仿真运行状态。 */
typedef enum { APP_SIM_IDLE, APP_SIM_RUNNING, APP_SIM_DONE } App_SimStatus_t;

/** @brief 一轮仿真的用户设置。 */
typedef struct {
  App_SimController_t controller;   /**< P、PD 或 PID。 */
  App_SimDisturbance_t disturbance; /**< 无、短脉冲或持续扰动。 */
  uint8_t limit_percent;            /**< 模拟执行量的对称上限，单位 %，范围 1 至 100。 */
  int8_t bias_deg;                  /**< 加到真实角上的固定测量偏差，单位 °，范围 -10 至 +10。 */
} App_AttitudeSimConfig_t;

/** @brief 同一轮运行的设置与结果，仿真时间从零开始。 */
typedef struct {
  App_AttitudeSimConfig_t config; /**< 启动时锁定的设置。 */
  App_SimStatus_t status;         /**< 当前状态。 */
  uint32_t elapsed_ms;            /**< 已推进的仿真时间，ms。 */
  uint32_t recovery_ms;           /**< 扰动结束后至最后一次进入误差带的耗时，ms。 */
  uint32_t limit_first_ms;        /**< 首段限幅起点，ms。 */
  uint32_t limit_end_ms;          /**< 首段限幅终点，ms。 */
  uint32_t limited_ms;            /**< 本轮总限幅时间，ms。 */
  float actual_deg;               /**< 模型真实角，°。 */
  float feedback_deg;             /**< 带测量偏差的反馈角，°。 */
  float rate_dps;                 /**< 模型转动角速度，°/s。 */
  float min_deg;                  /**< 真实角最小值，°。反馈尚未参与本值。 */
  float max_deg;                  /**< 真实角最大值，°。 */
  float reverse_peak_deg;         /**< 首次越出误差带后，反向一侧最远的带符号角度，°。 */
  float requested_percent;        /**< 当前时步请求执行量，带符号 %。 */
  float applied_percent;          /**< 同一时步限幅后的执行量，带符号 %。 */
  float peak_request_percent;     /**< 请求执行量绝对值最大时的原始有符号读数，%。 */
  float paired_applied_percent;   /**< 峰值请求时实际施加的执行量，%。 */
  uint8_t recovered;              /**< 结束时真实角已连续 500 ms 在 ±0.40° 内。 */
} App_AttitudeSimResult_t;

uint8_t App_StartAttitudeSim(const App_AttitudeSimConfig_t *config);
void App_ResetAttitudeSim(void);
void App_StepAttitudeSim(void);
const App_AttitudeSimResult_t *App_AttitudeSimResult(void);

#endif
