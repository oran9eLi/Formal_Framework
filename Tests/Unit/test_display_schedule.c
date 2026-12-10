/**
 * @file test_display_schedule.c
 * @brief 主机运行真实显示任务，模拟时钟、页面积压、抢占和快照准备成本。
 */
#include <assert.h>
#include <setjmp.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
typedef int BaseType_t;
typedef void *TaskHandle_t;
typedef uint32_t TickType_t;
#define pdMS_TO_TICKS(ms) ((TickType_t)(ms))
static TickType_t xTaskGetTickCount(void);
static void vTaskDelayUntil(TickType_t *last, TickType_t step);
static void vTaskDelay(TickType_t delay);
#include "../../Business/Src/business_task_template.c"

static jmp_buf done;
static uint32_t origin, tick, us, steps, busy_steps, limit, samples[10], count, beats, overrun;
static unsigned phase;

/** @brief 启动延时不计入稳定运行的调度时间。 */
static void vTaskDelay(TickType_t delay) { assert(delay == BUSINESS_DISPLAY_STARTUP_DELAY_MS); }
static TickType_t xTaskGetTickCount(void) { return tick; }
uint32_t Business_PlatformGetMs(void) { return tick; }
uint32_t App_RuntimeGetUs(void) { return us; }
Px4Lite_Result_t Px4Lite_RegistryStart(Px4Lite_ModuleId_t id, uint32_t now)
{ assert(id == PX4LITE_MODULE_DISPLAY && now == origin); return PX4LITE_OK; }
Business_ServiceResult_t Business_DisplayPollTouch(uint32_t now)
{ assert(now == tick && phase == 0U); phase = 1U; us += 100U; return BUSINESS_SERVICE_OK; }
Business_ServiceResult_t Business_DisplayPollKey(uint32_t now)
{ assert(now == tick && phase == 1U); phase = 2U; return BUSINESS_SERVICE_IDLE; }
Business_ServiceResult_t Business_DisplayPrepareSnapshot(uint32_t now)
{
  assert(phase == 2U && count < 10U);
  samples[count++] = now - origin;
  phase = 3U;
  us += 300U;
  return BUSINESS_SERVICE_OK;
}
/** @brief 校验触摸和快照耗时均已扣除。模拟一次跨过多个周期的抢占。 */
Business_ServiceResult_t Business_DisplayRefreshStep(uint32_t now, uint32_t budget)
{
  assert(now == tick && (phase == 2U || phase == 3U));
  assert(budget == (phase == 3U ? 1600U : 1900U));
  if (overrun && steps == 0U) { tick += 26U; us += 26000U; }
  phase = 4U;
  return BUSINESS_SERVICE_OK;
}
uint8_t Business_DisplayNeedsImmediateRefresh(void) { return steps < busy_steps; }
void Business_DisplayReportResult(Business_ServiceResult_t result, uint32_t now)
{ (void)now; assert(result == BUSINESS_SERVICE_OK); }
Px4Lite_Result_t App_CopyRuntimeStats(App_RuntimeSnapshot_t *out, uint32_t now)
{ (void)now; memset(out, 0, sizeof(*out)); return PX4LITE_OK; }
void App_ReportDisplayRuntime(const App_DisplayRuntime_t *sample)
{ assert(sample->overruns == (unsigned)(overrun && steps == 0U)); }
void Business_StatusHeartbeat(Business_ComponentId_t id)
{ assert(id == BUSINESS_COMPONENT_DISPLAY && phase == 4U); beats++; phase = 0U; }

/** @brief 到期时间必须始终在未来，禁止超时后连跑多次触摸与重绘。 */
static void vTaskDelayUntil(TickType_t *last, TickType_t step)
{
  if (overrun && steps == 0U) { assert(*last == tick && step == 1U); }
  else { assert(step == (steps < busy_steps ? 5U : 10U)); }
  *last += step;
  assert((int32_t)(*last - tick) > 0);
  tick = *last;
  if (++steps == limit) { longjmp(done, 1); }
}

/** @brief 在毫秒回绕前启动，覆盖忙闲切换、长时间积压和空闲快照间隔。 */
static void RunDisplay(uint32_t busy, uint32_t iterations, uint32_t stall)
{
  origin = tick = UINT32_MAX - 57U;
  us = UINT32_MAX - 200U;
  busy_steps = busy; limit = iterations; overrun = stall;
  steps = count = beats = phase = 0U;
  if (setjmp(done) == 0) { Business_DisplayServiceTask(NULL); }
  assert(beats == limit && samples[0] == 0U);
}

/** @brief 使用调度时钟检查目标间隔，不代表实板帧率。 */
int main(void)
{
  RunDisplay(0U, 31U, 0U);
  assert(count == 4U && samples[1] == 100U && samples[3] == 300U);
  RunDisplay(80U, 81U, 0U);
  assert(count == 3U && samples[1] == 200U && samples[2] == 400U);
  RunDisplay(30U, 42U, 0U);
  assert(count == 3U && samples[1] == 160U && samples[2] == 260U);
  RunDisplay(3U, 5U, 1U);
  assert(tick - origin == 57U);
  puts("Display schedule PASS: busy 5ms, idle 10ms, snapshots 100-200ms, rollover, overrun, budget");
  return 0;
}
