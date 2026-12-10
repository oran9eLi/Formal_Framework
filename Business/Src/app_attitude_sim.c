/**
 * @file app_attitude_sim.c
 * @brief 以固定步长推进独立单轴模型，并在常量大小内存中累积读数。
 * @details 状态由显示任务单写。模型只使用仿真参数，执行量不会进入实机控制链路。
 */
#include "app_attitude_sim.h"

#include <string.h>

#define SIM_STEP_MS          5U
#define SIM_CHUNK_STEPS       12U
#define SIM_DURATION_MS       22000U
#define SIM_PULSE_MS          450U
#define SIM_SETTLED_DWELL_MS  500U
#define SIM_SETTLED_BAND_DEG  0.4f

static App_AttitudeSimResult_t s_result;
static float s_integral_deg_s;
static uint32_t s_last_outside_ms;
static int8_t s_first_excursion;
static uint8_t s_first_limit_finished;

/** @brief 清除本轮状态和结果，保留界面独立维护的选项。 */
void App_ResetAttitudeSim(void)
{
  memset(&s_result, 0, sizeof(s_result));
  s_integral_deg_s = 0.0f;
  s_last_outside_ms = 0U;
  s_first_excursion = 0;
  s_first_limit_finished = 0U;
}

/** @brief 校验并锁定本轮设置；运行中拒绝覆盖。 */
uint8_t App_StartAttitudeSim(const App_AttitudeSimConfig_t *config)
{
  if (config == 0 || s_result.status == APP_SIM_RUNNING ||
      (unsigned int)config->controller >= APP_SIM_CONTROLLER_COUNT ||
      (unsigned int)config->disturbance >= APP_SIM_DISTURBANCE_COUNT ||
      config->limit_percent == 0U || config->limit_percent > 100U ||
      config->bias_deg < -10 || config->bias_deg > 10) { return 0U; }
  App_ResetAttitudeSim();
  s_result.config = *config;
  s_result.status = APP_SIM_RUNNING;
  s_result.feedback_deg = (float)config->bias_deg;
  return 1U;
}

/** @brief 计算外部扰动等效角加速度，单位 °/s²。 */
static float SimDisturbance(void)
{
  if (s_result.config.disturbance == APP_SIM_STEADY) { return 5.0f; }
  if (s_result.config.disturbance == APP_SIM_PULSE && s_result.elapsed_ms < SIM_PULSE_MS) { return 14.0f; }
  return 0.0f;
}

/** @brief 推进 5 ms；采用速率形式 D 项，限幅时有条件积分以防持续累积。 */
static void SimStep(void)
{
  const float dt_s = (float)SIM_STEP_MS / 1000.0f;
  const float limit = (float)s_result.config.limit_percent;
  const uint8_t integral_enabled = (uint8_t)(s_result.config.controller == APP_SIM_PID);
  const float error_deg = -s_result.feedback_deg;
  float request = 4.0f * error_deg;
  float applied;

  if (s_result.config.controller != APP_SIM_P) { request -= 2.5f * s_result.rate_dps; }
  if (integral_enabled != 0U) { request += s_integral_deg_s; }
  applied = (request > limit) ? limit : ((request < -limit) ? -limit : request);
  if (request != applied) {
    if (s_result.limited_ms == 0U) { s_result.limit_first_ms = s_result.elapsed_ms; }
    if (s_first_limit_finished == 0U) { s_result.limit_end_ms = s_result.elapsed_ms + SIM_STEP_MS; }
    s_result.limited_ms += SIM_STEP_MS;
  } else if (s_result.limited_ms != 0U) { s_first_limit_finished = 1U; }
  if (integral_enabled != 0U &&
      ((request == applied) || ((request > limit) && (error_deg < 0.0f)) ||
       ((request < -limit) && (error_deg > 0.0f)))) { s_integral_deg_s += error_deg * dt_s; }
  s_result.requested_percent = request;
  s_result.applied_percent = applied;
  if ((request > s_result.peak_request_percent && request > -s_result.peak_request_percent) ||
      (request < s_result.peak_request_percent && request < -s_result.peak_request_percent)) {
    s_result.peak_request_percent = request;
    s_result.paired_applied_percent = applied;
  }

  /* 单轴归一化模型：执行量按 1 % 对应 1 °/s²，另加外部扰动和线性阻尼。 */
  s_result.rate_dps += (applied + SimDisturbance() - 0.5f * s_result.rate_dps) * dt_s;
  s_result.actual_deg += s_result.rate_dps * dt_s;
  s_result.feedback_deg = s_result.actual_deg + (float)s_result.config.bias_deg;
  s_result.elapsed_ms += SIM_STEP_MS;
  if (s_result.actual_deg < s_result.min_deg) { s_result.min_deg = s_result.actual_deg; }
  if (s_result.actual_deg > s_result.max_deg) { s_result.max_deg = s_result.actual_deg; }
  if (s_result.actual_deg < -SIM_SETTLED_BAND_DEG || s_result.actual_deg > SIM_SETTLED_BAND_DEG) {
    s_last_outside_ms = s_result.elapsed_ms;
    if (s_first_excursion == 0) { s_first_excursion = (s_result.actual_deg > 0.0f) ? 1 : -1; }
  }
  if ((s_first_excursion > 0 && s_result.actual_deg < s_result.reverse_peak_deg) ||
      (s_first_excursion < 0 && s_result.actual_deg > s_result.reverse_peak_deg)) {
    s_result.reverse_peak_deg = s_result.actual_deg;
  }
  if (s_result.elapsed_ms >= SIM_DURATION_MS) {
    const uint32_t disturbance_end = (s_result.config.disturbance == APP_SIM_PULSE) ? SIM_PULSE_MS : 0U;
    s_result.status = APP_SIM_DONE;
    s_result.recovered = (uint8_t)((SIM_DURATION_MS - s_last_outside_ms) >= SIM_SETTLED_DWELL_MS);
    s_result.recovery_ms = (s_last_outside_ms > disturbance_end) ? (s_last_outside_ms - disturbance_end) : 0U;
  }
}

/** @brief 在显示服务触摸轮询之后工作，空闲直接返回，每次最多推进固定步数。 */
void App_StepAttitudeSim(void)
{
  uint8_t step;
  for (step = 0U; step < SIM_CHUNK_STEPS && s_result.status == APP_SIM_RUNNING; step++) { SimStep(); }
}

/** @brief 返回显示任务内使用的只读结果，调用者不得跨任务持有。 */
const App_AttitudeSimResult_t *App_AttitudeSimResult(void)
{
  return &s_result;
}
