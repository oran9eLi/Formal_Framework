/** @file test_attitude_sim.c @brief 验证独立设置、对照结果、限幅和重置。 */
#include "app_attitude_sim.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>

/** @brief 完整执行一轮，并确认固定步数与设置锁定。 */
static App_AttitudeSimResult_t Run(App_AttitudeSimConfig_t config)
{
  unsigned int i;
  assert(App_StartAttitudeSim(&config));
  assert(!App_StartAttitudeSim(&config));
  for (i = 0U; i < 400U && App_AttitudeSimResult()->status == APP_SIM_RUNNING; i++) {
    App_StepAttitudeSim();
  }
  assert(App_AttitudeSimResult()->status == APP_SIM_DONE);
  assert(App_AttitudeSimResult()->elapsed_ms == 22000U);
  assert(App_AttitudeSimResult()->config.bias_deg == config.bias_deg);
  return *App_AttitudeSimResult();
}

int main(void)
{
  App_AttitudeSimConfig_t config = {APP_SIM_P, APP_SIM_PULSE, 30U, 0};
  App_AttitudeSimResult_t p = Run(config);
  App_AttitudeSimResult_t pd;
  App_AttitudeSimResult_t limited;
  App_AttitudeSimResult_t steady;
  App_AttitudeSimResult_t pid;
  App_AttitudeSimResult_t bias;

  config.controller = APP_SIM_PD;
  pd = Run(config);
  assert(p.recovered && pd.recovered && p.recovery_ms > pd.recovery_ms);
  assert(fabsf(p.reverse_peak_deg) > fabsf(pd.reverse_peak_deg));
  assert(pd.limited_ms == 0U);
  config.limit_percent = 3U;
  limited = Run(config);
  assert(limited.recovered && limited.recovery_ms > pd.recovery_ms);
  assert(limited.limit_first_ms < limited.limit_end_ms);
  assert(limited.limited_ms >= limited.limit_end_ms - limited.limit_first_ms);
  assert(fabsf(limited.paired_applied_percent) == 3.0f);
  assert(fabsf(limited.peak_request_percent) > 3.0f);

  config.limit_percent = 30U;
  config.disturbance = APP_SIM_STEADY;
  steady = Run(config);
  config.controller = APP_SIM_PID;
  pid = Run(config);
  assert(!steady.recovered && pid.recovered);
  assert(steady.actual_deg > 1.0f && fabsf(pid.actual_deg) < 0.01f);

  config.controller = APP_SIM_PD;
  config.disturbance = APP_SIM_CALM;
  config.bias_deg = 3;
  bias = Run(config);
  assert(!bias.recovered && fabsf(bias.actual_deg + 3.0f) < 0.01f && fabsf(bias.feedback_deg) < 0.01f);
  config.bias_deg = -3;
  bias = Run(config);
  assert(fabsf(bias.actual_deg - 3.0f) < 0.01f && fabsf(bias.feedback_deg) < 0.01f);

  config.limit_percent = 0U;
  assert(!App_StartAttitudeSim(&config) && App_AttitudeSimResult()->status == APP_SIM_DONE);
  App_ResetAttitudeSim();
  App_StepAttitudeSim();
  assert(App_AttitudeSimResult()->status == APP_SIM_IDLE && App_AttitudeSimResult()->elapsed_ms == 0U);
  printf("P settling %lu ms, PD %lu ms, limited %lu ms (%lu ms total)\n",
    (unsigned long)p.recovery_ms, (unsigned long)pd.recovery_ms,
    (unsigned long)limited.recovery_ms, (unsigned long)limited.limited_ms);
  return 0;
}
