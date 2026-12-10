/**
 * @file business_task_template.c
 * @brief Business 层系统、采集和按绘制进度调度的显示任务。
 *
 * @details
 * Business 任务只通过应用数据接口消费 Framework 快照，不直接访问 BSP、Sensor
 * 或驱动私有变量。周期任务使用 `vTaskDelayUntil()` 推进节拍。
 */

#include "business_task_template.h"

#include "business_template_config.h"
#include "app_message_log.h"
#include "app_data_api.h"
#include "app_attitude_sim.h"
#include "FreeRTOS.h"
#include "px4lite_registry.h"
#include "task.h"

#define BUSINESS_LOG_LEVEL_INFO 1U

#if BUSINESS_ENABLE_DISPLAY
/**
 * @brief 执行支持回绕的毫秒 deadline 判断。
 *
 * @param[in] now_ms 当前系统毫秒时间。
 * @param[in] deadline_ms 目标 deadline，单位：ms。
 *
 * @return 1 表示 deadline 已到达，0 表示尚未到达。
 */
static uint8_t Business_TimeReached(uint32_t now_ms, uint32_t deadline_ms)
{
  return (((int32_t)(now_ms - deadline_ms)) >= 0) ? 1U : 0U;
}
#endif

/**
 * @brief Business 系统任务入口。
 *
 * @param[in] argument FreeRTOS 任务参数，当前未使用。
 *
 * @note 周期为 `BUSINESS_SYSTEM_PERIOD_MS`，负责启动日志、应用注册表轮询和系统心跳。
 */
void Business_SystemTask(void *argument)
{
  Business_LogRecord_t startup_record;
  TickType_t last_wake;

  (void)argument;
  startup_record.timestamp_ms = Business_PlatformGetMs();
  startup_record.source_id    = (uint16_t)BUSINESS_COMPONENT_SYSTEM;
  startup_record.level        = BUSINESS_LOG_LEVEL_INFO;
  startup_record.reserved     = 0U;
  startup_record.field        = "system.startup";
  startup_record.value        = "ok";

  /* 启动日志是边沿事件，只写一次。 */
  (void)Business_LogWrite(&startup_record);
  last_wake = xTaskGetTickCount();

  for (;;) {
    uint32_t now_ms = Business_PlatformGetMs();

    Business_RegistryPoll(now_ms);
    App_RuntimeStatsStep(now_ms);
    Business_StatusHeartbeat(BUSINESS_COMPONENT_SYSTEM);
    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(BUSINESS_SYSTEM_PERIOD_MS));
  }
}

/**
 * @brief Business 采集任务入口。
 *
 * @param[in] argument FreeRTOS 任务参数，当前未使用。
 *
 * @note 周期为 `BUSINESS_ACQUISITION_PERIOD_MS`，负责复制 Navigation 快照并发布业务事件。
 */
void Business_AcquisitionTask(void *argument)
{
  TickType_t last_wake;

  (void)argument;
  App_MessageLogInit(Business_PlatformGetMs());
  last_wake = xTaskGetTickCount();

  for (;;) {
    uint32_t now_ms = Business_PlatformGetMs();

    App_MessageLogUpdate(now_ms);
#if BUSINESS_ENABLE_LOCAL_OBSERVATION
    App_ObservationWorkRun(now_ms);
#endif
    (void)Business_AcquisitionRunOnce(now_ms);
    Business_StatusHeartbeat(BUSINESS_COMPONENT_ACQUISITION);
    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(BUSINESS_ACQUISITION_PERIOD_MS));
  }
}

/**
 * @brief Business 显示服务任务入口。
 *
 * @param[in] argument FreeRTOS 任务参数，当前未使用。
 *
 * @note 触摸轮询优先于页面刷新；页面刷新通过预算化 step 防止阻塞传感器采集。
 */
void Business_DisplayServiceTask(void *argument)
{
#if BUSINESS_ENABLE_DISPLAY
  TickType_t last_wake;
  uint32_t next_refresh_ms;
  uint8_t report_due = 0U;
  uint8_t pending = 0U;

  (void)argument;

  /* Let the independently powered LCD controller complete its cold-start ramp. */
  vTaskDelay(pdMS_TO_TICKS(BUSINESS_DISPLAY_STARTUP_DELAY_MS));

  last_wake = xTaskGetTickCount();
  for (;;) {
    uint32_t init_ms = Business_PlatformGetMs();

    if (Px4Lite_RegistryStart(PX4LITE_MODULE_DISPLAY, init_ms) == PX4LITE_OK) { break; }
    Business_StatusHeartbeat(BUSINESS_COMPONENT_DISPLAY);
    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(BUSINESS_DISPLAY_INIT_RETRY_MS));
  }

  last_wake       = xTaskGetTickCount();
  next_refresh_ms = Business_PlatformGetMs();

  for (;;) {
    Business_ServiceResult_t result;
    uint32_t now_ms = Business_PlatformGetMs();
    uint32_t service_started_us = App_RuntimeGetUs();

    /*
     * Input is always serviced first. Display refresh cannot suppress
     * touch polling merely because one refresh step failed.
     */
    result = Business_DisplayPollTouch(now_ms);
    if ((result != BUSINESS_SERVICE_OK) && (result != BUSINESS_SERVICE_IDLE)) { Business_DisplayReportResult(result, now_ms); }

    /* KEY0 弹出隐藏页：按下边沿即切页，整页重绘由下方立即刷新路径处理 */
    result = Business_DisplayPollKey(now_ms);
    if ((result != BUSINESS_SERVICE_OK) && (result != BUSINESS_SERVICE_IDLE)) { Business_DisplayReportResult(result, now_ms); }
    App_StepAttitudeSim();

    /* 优先画完上一批。持续繁忙时仍每200ms取新数据，错过的快照不补跑。 */
    if (Business_TimeReached(now_ms, next_refresh_ms) &&
        (!pending || (uint32_t)(now_ms - next_refresh_ms) >=
                     BUSINESS_DISPLAY_MAX_SNAPSHOT_MS - BUSINESS_DISPLAY_REFRESH_PERIOD_MS)) {
      result = Business_DisplayPrepareSnapshot(now_ms);
      if (result != BUSINESS_SERVICE_OK) {
        Business_DisplayReportResult(result, now_ms);
      }
      next_refresh_ms = now_ms + BUSINESS_DISPLAY_REFRESH_PERIOD_MS;
      report_due      = 1U;
    }

    /* 每轮推进LVGL输入及绘制。快照准备和触摸同样计入2ms软预算。 */
    {
      uint32_t preparation_us = App_RuntimeGetUs() - service_started_us;
      uint32_t remaining_us = (preparation_us < BUSINESS_DISPLAY_REFRESH_BUDGET_US) ?
        BUSINESS_DISPLAY_REFRESH_BUDGET_US - preparation_us : 0U;
      result = Business_DisplayRefreshStep(now_ms, remaining_us);
    }
    if (result != BUSINESS_SERVICE_BUSY) {
      if ((report_due != 0U) || (result != BUSINESS_SERVICE_OK)) {
        Business_DisplayReportResult(result, now_ms);
        report_due = 0U;
      }
    }

    {
      App_RuntimeSnapshot_t runtime;
      (void)App_CopyRuntimeStats(&runtime, now_ms);
      runtime.display.measured_ms = now_ms;
      runtime.display.service_us = App_RuntimeGetUs() - service_started_us;
      if (runtime.display.service_us > runtime.display.service_max_us) { runtime.display.service_max_us = runtime.display.service_us; }
      if (runtime.display.service_us > BUSINESS_DISPLAY_REFRESH_BUDGET_US) { runtime.display.overruns++; }
      App_ReportDisplayRuntime(&runtime.display);
    }
    Business_StatusHeartbeat(BUSINESS_COMPONENT_DISPLAY);
    /* 触摸回调可能刚提交切页请求。超时后放弃已错过的节拍，至少让出一个tick。 */
    pending = Business_DisplayNeedsImmediateRefresh();
    {
      TickType_t period = pdMS_TO_TICKS(pending ? BUSINESS_DISPLAY_BUSY_PERIOD_MS : BUSINESS_DISPLAY_SERVICE_PERIOD_MS);
      TickType_t tick = xTaskGetTickCount();
      if ((TickType_t)(tick - last_wake) >= period) {
        last_wake = tick;
        period = 1U;
      }
      vTaskDelayUntil(&last_wake, period);
    }
  }
#else
  (void)argument;
  vTaskDelete(0);
#endif
}
