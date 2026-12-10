/**
 * @file business_template_config.h
 * @brief 配置 Business 任务周期、栈大小、优先级和显示刷新参数。
 *
 * @details
 * Business 配置只描述应用层任务行为。Framework 固定任务配置在
 * `px4lite_config.h`，BSP 硬件资源配置在 `bsp_config.h`。
 */

#ifndef BUSINESS_TEMPLATE_CONFIG_H
#define BUSINESS_TEMPLATE_CONFIG_H

/* 架构上启用显示；真实显示驱动未就绪时，display adapter 返回 NOT_READY。 */
#define BUSINESS_ENABLE_DISPLAY               1U

/** @brief 本机 Observe 曲线和采样历史，远端版默认关闭。 */
#ifndef BUSINESS_ENABLE_LOCAL_OBSERVATION
#define BUSINESS_ENABLE_LOCAL_OBSERVATION      0U
#endif

#define BUSINESS_EVENT_QUEUE_LENGTH           8U
#define BUSINESS_SYSTEM_PERIOD_MS             1000U
#define BUSINESS_ACQUISITION_PERIOD_MS        200U
#define BUSINESS_PRIORITY_SYSTEM              (tskIDLE_PRIORITY + 2U)
#define BUSINESS_PRIORITY_ACQUISITION         (tskIDLE_PRIORITY + 2U)
#define BUSINESS_SYSTEM_TASK_STACK_WORDS      384U
#define BUSINESS_ACQUISITION_TASK_STACK_WORDS 512U

#define BUSINESS_DISPLAY_SERVICE_PERIOD_MS    10U  /**< 空闲时显示服务周期，与触摸轮询对齐。 */
#define BUSINESS_DISPLAY_BUSY_PERIOD_MS        5U  /**< 布局或条带未完成时的续绘周期，ms。 */
#define BUSINESS_DISPLAY_REFRESH_PERIOD_MS   100U  /**< 常规数据快照间隔，ms。 */
#define BUSINESS_DISPLAY_MAX_SNAPSHOT_MS     200U  /**< 持续重绘时仍保留原有快照节拍，ms。 */
#define BUSINESS_DISPLAY_REFRESH_BUDGET_US    2000U
#define BUSINESS_DISPLAY_STARTUP_DELAY_MS      150U
#define BUSINESS_DISPLAY_HEARTBEAT_MIN_MS 2000U /**< 显示初始化/重试进展期限，单位 ms。 */
#define BUSINESS_DISPLAY_INIT_RETRY_MS         500U
#define BUSINESS_PRIORITY_DISPLAY             (tskIDLE_PRIORITY + 1U)
#define BUSINESS_DISPLAY_TASK_STACK_WORDS     1280U

#endif
