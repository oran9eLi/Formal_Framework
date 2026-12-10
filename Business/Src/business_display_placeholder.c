/**
 * @file business_display_placeholder.c
 * @brief 将真实 Display 模块适配到 Business 显示任务钩子。
 */

#include "business_task_template.h"

#include "display.h"

/**
 * @brief 将 Display 层结果转换为 Business 服务结果。
 */
static Business_ServiceResult_t Business_DisplayMapResult(Display_Result_t result)
{
  if (result == DISPLAY_OK) { return BUSINESS_SERVICE_OK; }

  if (result == DISPLAY_NOT_READY) { return BUSINESS_SERVICE_NOT_READY; }

  return BUSINESS_SERVICE_ERROR;
}

/**
 * @brief 通过真实 Display 模块轮询触摸输入。
 */
Business_ServiceResult_t Business_DisplayPollTouch(uint32_t now_ms)
{
  (void)now_ms;
  return Business_DisplayMapResult(Display_PollTouch());
}

/**
 * @brief 通过真实 Display 模块轮询 KEY0 按键(弹出隐藏页)。
 */
Business_ServiceResult_t Business_DisplayPollKey(uint32_t now_ms)
{
  (void)now_ms;
  return Business_DisplayMapResult(Display_PollKey());
}

/**
 * @brief 查询显示层是否有待处理的页面请求或未完成的绘制。
 */
uint8_t Business_DisplayNeedsImmediateRefresh(void)
{
  return Display_HasPendingRedraw();
}

/**
 * @brief 从应用只读 API 准备一份一致的显示快照。
 */
Business_ServiceResult_t Business_DisplayPrepareSnapshot(uint32_t now_ms)
{
  return Business_DisplayMapResult(Display_PrepareSnapshot(now_ms));
}

/**
 * @brief 推进一次带预算限制的显示刷新步骤。
 */
Business_ServiceResult_t Business_DisplayRefreshStep(uint32_t now_ms, uint32_t budget_us)
{
  Display_Result_t result;

  result = Display_RefreshStep(now_ms, budget_us);
  if (result == DISPLAY_NOT_READY) { return BUSINESS_SERVICE_BUSY; }

  return Business_DisplayMapResult(result);
}
