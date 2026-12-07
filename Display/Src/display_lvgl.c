/**
 * @file display_lvgl.c
 * @brief Display 层固定容量 LVGL 工作区、两层本机导航及活动告警视图。
 * @details 数据经display门面及App只读接口输入；圆圈沿用app_display_model的显示参考，
 * 不读取BSP、驱动私有数据或topic，不改变采集、估计及其他页面节拍。
 * 启动一次性创建控件和样式。切页只复用平铺控件，禁止清屏销毁/重建和隐式控制操作。
 */
#include "display_lvgl.h"
#include "business_template_config.h"
#if BUSINESS_ENABLE_LOCAL_OBSERVATION
#include "display_observation.h"
#endif
#include "display_hud_present.h"
#include "display_hud_masks.h"
#include "app_data_api.h"
#include "app_display_model.h"
#include "display_lvgl_font_zh.h"
#include "display_lvgl_numeric_font.h"
#include "display_gt911.h"
#include "lv_port_disp.h"
#include "lv_port_indev.h"
#include "px4lite_config.h"
#include "px4lite_faults.h"
#include "lvgl.h"
#include <stdio.h>
#include <stdarg.h>
#include <string.h>
#include <math.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif
#define HZ_PX_PER_DEG 2.6f
#define HZ_ROLL_SIGN 1.0f
#define HZ_PITCH_SIGN 1.0f
#define HZ_YAW_SIGN 1.0f
#define HZ_YAW_OFFSET_DEG 0.0f
/** @brief 仅姿态页圆圈请求20Hz新画面；准备受2ms软预算约束，整帧另作有界集中提交。 */
#define DISPLAY_LVGL_HUD_PERIOD_MS 50U
#define DISPLAY_LVGL_VALUE_TEXT_LEN 32U
#define UI_LABEL_COUNT 48U
#define UI_BUTTON_COUNT 16U
#define UI_NAV_COUNT ((uint8_t)(DISPLAY_HMI_PAGE_ALARM - DISPLAY_HMI_PAGE_SELF_CHECK + 1U))
#define UI_STATUS_COUNT 12U
#define UI_ALARM_CAP 16U
#define UI_TEXT_SLOT_COUNT (UI_LABEL_COUNT + UI_BUTTON_COUNT)
#define UI_ALARM_SUMMARY_ROW 8U
#define UI_ALARM_SUMMARY_COUNT 2U
#define UI_TEXT_ROWS (UI_ALARM_SUMMARY_ROW + UI_ALARM_SUMMARY_COUNT)
#define UI_ROW_TEXT_LEN 128U
#define UI_COLOR_TEXT 0xDCE8F2U
#define UI_COLOR_MUTED 0x8BA0B4U
#define UI_COLOR_ACCENT 0x28BDCDU
#define UI_COLOR_WARN 0xF2C14EU
#define UI_COLOR_ERROR 0xF76D7EU
#define UI_MODULE_OPEN_MASK ((PX4LITE_ENABLE_GNSS << PX4LITE_MODULE_GNSS) | (PX4LITE_ENABLE_IMU << PX4LITE_MODULE_IMU) | \
  (PX4LITE_ENABLE_BARO << PX4LITE_MODULE_BARO) | (PX4LITE_ENABLE_LORA << PX4LITE_MODULE_LORA) | \
  (PX4LITE_ENABLE_REMOTE_ID << PX4LITE_MODULE_REMOTE_ID))
#define UI_SELF_CHECK_MODULE_LINKS ((1UL << PX4LITE_MODULE_BARO) | (1UL << PX4LITE_MODULE_REMOTE_ID))
#if PX4LITE_ENABLE_BATTERY2
#define UI_SUPPLY_VOLTAGE_ID DISPLAY_HMI_VAR_MOTOR_BAT_VOLTAGE
#define UI_SUPPLY_CURRENT_ID DISPLAY_HMI_VAR_MOTOR_BAT_CURRENT
#else
#define UI_SUPPLY_VOLTAGE_ID DISPLAY_HMI_VAR_BATTERY_VOLTAGE
#define UI_SUPPLY_CURRENT_ID DISPLAY_HMI_VAR_BATTERY_CURRENT
#endif

/** @brief HMI 数值绑定；静态文本寿命覆盖全部页面。 */
typedef struct {
  lv_obj_t *label; /**< 当前工作区标签，未显示为 NULL。 */
  char text[DISPLAY_LVGL_VALUE_TEXT_LEN]; /**< 带单位格式化值，字节数含终止符。 */
} Display_LvglValueSlot_t;
/** @brief 单一按钮回调的动作编号；切页不重绑 LVGL 事件描述符。 */
typedef enum {
  UI_ACTION_NONE, UI_ACTION_PAGE, UI_ACTION_BACK, UI_ACTION_FREEZE,
  UI_ACTION_ALARM_NEXT, UI_ACTION_DIAG_NEXT,
  UI_ACTION_MOTOR_MODE, UI_ACTION_RAMP, UI_ACTION_ESTOP, UI_ACTION_DOWN,
  UI_ACTION_ATTITUDE, UI_ACTION_COMM_VIEW, UI_ACTION_LAB_DATA, UI_ACTION_LAB_INTERVAL,
  UI_ACTION_LAB_COMMAND, UI_ACTION_CHANNEL,
  UI_ACTION_DETAILS_NEXT, UI_ACTION_MOTOR_CHANNEL, UI_ACTION_MOTOR_STEP,
  UI_ACTION_CAPTURE_SOURCE, UI_ACTION_CAPTURE_RUN, UI_ACTION_CAPTURE_CLEAR,
  UI_ACTION_CAPTURE_MODE, UI_ACTION_CAPTURE_NEXT, UI_ACTION_CAPTURE_SELECT, UI_ACTION_SERIAL_CLEAR, UI_ACTION_SERIAL_CAPTURE,
  UI_ACTION_OBSERVE_GROUP, UI_ACTION_OBSERVE_FIELD, UI_ACTION_OBSERVE_INTERVAL,
  UI_ACTION_OBSERVE_RUN, UI_ACTION_OBSERVE_FREEZE, UI_ACTION_OBSERVE_REF, UI_ACTION_RECORD_RUN, UI_ACTION_RECORD_INTERVAL,
  UI_ACTION_MOTOR_LOCK,
  UI_ACTION_MODULE_OPEN
} UiAction_t;
/** @brief 固定按钮描述；参数仅由显示任务修改。 */
typedef struct {
  lv_obj_t *obj; /**< 点击对象。 */
  lv_obj_t *label; /**< 静态按钮标题。 */
  UiAction_t action; /**< 当前页面动作。 */
  uint16_t argument; /**< 页面、动作或节点编号。 */
} UiButton_t;
/** @brief 自检网格绑定实际模块状态，电机不推断机械健康。 */
typedef struct {
  Px4Lite_ModuleId_t id; /**< 模块编号。 */
  const char *name; /**< 简短对象名。 */
} UiModule_t;

static const UiModule_t s_modules[UI_STATUS_COUNT] = {
  {PX4LITE_MODULE_GNSS, "GNSS"}, {PX4LITE_MODULE_IMU, "IMU"},
  {PX4LITE_MODULE_BARO, "Baro"}, {PX4LITE_MODULE_BATTERY, "Power"},
  {PX4LITE_MODULE_LORA, "LoRa"}, {PX4LITE_MODULE_5G, "5G UART"},
  {PX4LITE_MODULE_STORAGE, "SD"}, {PX4LITE_MODULE_REMOTE_ID, "RID UART"},
  {PX4LITE_MODULE_DISPLAY, "Display"}, {PX4LITE_MODULE_CONTROL, "Motor PWM"},
  {PX4LITE_MODULE_ALARM, "Alarm"}, {PX4LITE_MODULE_SYSTEM, "System"}
};
static const char * const s_main_titles[6] = {"\xE8""\x87""\xAA""\xE6""\xA3""\x80""", "\xE9""\xA3""\x9E""\xE8""\xA1""\x8C""", "\xE5""\xA7""\xBF""\xE6""\x80""\x81""", "\xE5""\xAE""\x9A""\xE4""\xBD""\x8D""", "\xE7""\x94""\xB5""\xE6""\x9C""\xBA""", "\xE5""\x91""\x8A""\xE8""\xAD""\xA6"""};
static const char * const s_module_names[PX4LITE_MODULE_COUNT] = {
  "GNSS", "IMU", "Baro", "Power", "LoRa", "5G UART", "SD", "RID UART",
  "Display", "Motor PWM", "Alarm", "System", "Estimator", "Business"
};
static Display_LvglValueSlot_t s_value_slots[DISPLAY_HMI_VAR_COUNT];
static uint32_t s_values[DISPLAY_HMI_VAR_COUNT];
static uint8_t s_value_valid[DISPLAY_HMI_VAR_COUNT];
static lv_obj_t *s_screen;
static lv_obj_t *s_labels[UI_LABEL_COUNT];
static UiButton_t s_buttons[UI_BUTTON_COUNT];
static lv_obj_t *s_dots[UI_STATUS_COUNT];
static lv_obj_t *s_panels[3];
static lv_obj_t *s_motor_pwm_bars[4];
static lv_obj_t *s_motor_pulse_labels[4];
static uint16_t s_motor_pulse_us[4];
static uint8_t s_motor_pulse_valid[4];
static char s_motor_pulse_text[4][16];
static uint8_t s_motor_slider_dragging[4];
static uint8_t s_motor_touch_value[4];
static uint8_t s_motor_touch_valid[4];
enum { UI_MOTOR_LOCK_TOUCH_NONE = 2U };
static uint8_t s_motor_lock_touch_target = UI_MOTOR_LOCK_TOUCH_NONE; /**< 按下时确认的动作：0 解锁，1 上锁。 */
static uint32_t s_motor_unlock_touch_stop_sequence; /**< 解锁手势按下时 Control 的急停序号。 */
static uint8_t s_motor_power_inhibited;
static uint8_t s_control_update_active;
static lv_obj_t *s_attitude_obj;
/** @brief 圆圈一帧固定角度及三角量；跨协作条带不修改，不影响其他HMI字段。 */
typedef struct {
  int16_t roll_deg10;  /**< 显示基准下横滚，单位0.1°。 */
  int16_t pitch_deg10; /**< 显示基准下俯仰，单位0.1°。 */
  int16_t yaw_deg10;   /**< 显示基准下相对航向，单位0.1°。 */
  uint8_t valid;      /**< 三姿态测量新鲜有效为1；0绘制灰盘。 */
  uint8_t ready;      /**< 已建立首个完整绘制快照为1。 */
  float roll_sin;     /**< 本帧横滚正弦，无量纲。 */
  float roll_cos;     /**< 本帧横滚余弦，无量纲。 */
  float yaw_sin;      /**< 本帧显示航向正弦，无量纲。 */
  float yaw_cos;      /**< 本帧显示航向余弦，无量纲。 */
} Display_LvglHudFrame_t;
static Display_LvglHudFrame_t s_hud;
static uint32_t s_hud_poll_ms; /**< 上次圆圈取数时刻，真实ms，可回绕。 */
static uint8_t s_hud_polled; /**< 区分尚未取数与合法0ms时刻。 */
static lv_obj_t *s_state_labels[UI_STATUS_COUNT];
static const char *s_state_text[UI_STATUS_COUNT]; /**< 自检行当前绑定的静态状态文字，重建行时重新绑定。 */
static lv_obj_t *s_row_labels[UI_TEXT_ROWS];
static char s_row_text[UI_TEXT_ROWS][UI_ROW_TEXT_LEN];
/** @brief 显示任务独占的格式化暂存；不为每个标签复制历史文本。 */
static char s_text_work[UI_ROW_TEXT_LEN];
static uint8_t s_text_pending[(UI_TEXT_SLOT_COUNT + 7U) / 8U]; /**< 固定标签槽待重算位。 */
static uint16_t s_row_written; /**< 本轮详情/原始报文实际填充行，每位对应一行。 */
static uint8_t s_content_pending; /**< 按钮动作引起的页面内容刷新请求。 */
static lv_obj_t *s_alarm_header;
static char s_alarm_header_text[24];
static lv_obj_t *s_page_info;
static char s_page_info_text[64];
static lv_obj_t *s_freeze_label;
static char s_runtime_text[96];
static lv_obj_t *s_runtime_label;
static lv_style_t s_base_style, s_label_style, s_button_style, s_panel_style;
static uint8_t s_label_used, s_button_used;
static uint8_t s_workspace_ready, s_lvgl_core_ready, s_lvgl_display_ready;
static uint32_t s_lvgl_memory_ms;
static uint8_t s_layout_stage;
static uint8_t s_value_pending[(DISPLAY_HMI_VAR_COUNT + 7U) / 8U];
static uint16_t s_value_cursor;
static uint8_t s_page_change_requested, s_layout_requested;
static uint8_t s_observation_frozen;
static uint8_t s_alarm_available;
static uint16_t s_alarm_count;
static uint32_t s_alarm_packed[UI_ALARM_CAP];
static App_AlarmSnapshot_t s_alarm_details;
static uint8_t s_alarm_offset, s_diag_offset;
static uint8_t s_diag_view;
static uint8_t s_details_kind, s_motor_selected;
static uint32_t s_details_due_ms;
static char s_control_feedback[24] = "local";
#if PX4LITE_ENABLE_LOCAL_CAPTURE
/** @brief MAVLink与双协议GNSS复用唯一静态选帧副本，不被捕获环覆盖修改。 */
static union { App_CaptureFrame_t mav; App_GnssCapturedFrame_t gnss; } s_selected_capture;
static uint32_t s_selected_session;
static uint8_t s_selected_ready, s_inspector_mode, s_inspector_page, s_inspector_row;
static uint8_t s_capture_pause_on_exit;
static uint8_t s_capture_desired_source=255U; /**< 页面切换待处理时保留明确来源意图。 */
#endif
static uint32_t s_secondary_due_ms; /**< 当前次级监视页的下一次刷新时刻，ms。 */

static uint8_t s_comm_view,s_comm_draft_ready,s_comm_interval_index=1U,s_comm_channel_index;
static uint8_t s_comm_node=1U;
static Px4Lite_LabData_t s_comm_data=PX4LITE_LAB_ATTITUDE;
static Px4Lite_LabSnapshot_t s_comm_state;
static const uint32_t s_comm_intervals[4]={1000U,2000U,5000U,10000U};
static const uint8_t s_comm_channels[4]={23U,26U,29U,32U};
static uint32_t s_next_comm_ms;
static uint32_t s_next_module_page_ms;
static App_ModuleExperimentDisplay_t s_module_experiment;
static uint32_t s_comm_feedback_until_ms;
static char s_local_product_id[21];
static const char * const s_comm_data_names[4]={"GNSS","Attitude","Power","Environment"};
static Display_HmiPage_t s_current_lvgl_page = DISPLAY_HMI_PAGE_SELF_CHECK;
static Display_HmiPage_t s_requested_page = DISPLAY_HMI_PAGE_SELF_CHECK;
static Display_HmiPage_t s_primary_page = DISPLAY_HMI_PAGE_SELF_CHECK;
static Display_HmiPage_t s_nav_highlight = DISPLAY_HMI_PAGE_LOGO; /**< 已着色的底栏入口，LOGO 表示无选中项。 */
static uint32_t s_last_tick_ms, s_next_status_ms;

/** @brief 通信页的本机统计入口和总视图数。 */
enum { UI_COMM_EXPERIMENT, UI_COMM_CONFIG, UI_COMM_LOCAL, UI_COMM_VIEW_COUNT };

/** @brief 详情页按此顺序轮换数据组，返回入口仍由主页面决定。 */
enum { UI_DETAILS_IMU, UI_DETAILS_GNSS, UI_DETAILS_POWER, UI_DETAILS_MOTOR, UI_DETAILS_COUNT };

/** @brief 树莓派模块与本机主页面的映射，保留原有页面编号。 */
static const struct {
  Px4Lite_ModuleId_t module; /**< 远端可控模块。 */
  Display_HmiPage_t page; /**< 该模块的主页面。 */
} s_experiment_pages[] = {
  {PX4LITE_MODULE_GNSS, DISPLAY_HMI_PAGE_DATA},
  {PX4LITE_MODULE_IMU, DISPLAY_HMI_PAGE_AIRCRAFT},
  {PX4LITE_MODULE_BARO, DISPLAY_HMI_PAGE_BARO},
  {PX4LITE_MODULE_LORA, DISPLAY_HMI_PAGE_HIDDEN},
  {PX4LITE_MODULE_REMOTE_ID, DISPLAY_HMI_PAGE_REMOTE_ID}
};

/** @brief 归并所属模块的主页面及详情，包括 GNSS 原始帧。 */
static Px4Lite_ModuleId_t UiExperimentPageModule(void)
{
  Display_HmiPage_t page = s_current_lvgl_page;
  unsigned int i;
  if (page == DISPLAY_HMI_PAGE_DETAILS) {
    if (s_details_kind == UI_DETAILS_IMU) { return PX4LITE_MODULE_IMU; }
    if (s_details_kind == UI_DETAILS_GNSS) { return PX4LITE_MODULE_GNSS; }
    return PX4LITE_MODULE_COUNT;
  }
#if PX4LITE_ENABLE_LOCAL_CAPTURE
  else if (page == DISPLAY_HMI_PAGE_NMEA) { page = DISPLAY_HMI_PAGE_DATA; }
#endif
  for (i = 0U; i < sizeof(s_experiment_pages) / sizeof(s_experiment_pages[0]); i++) {
    if (s_experiment_pages[i].page == page) { return s_experiment_pages[i].module; }
  }
  return PX4LITE_MODULE_COUNT;
}

/** @brief 显式停用使用固定占位，硬件离线仍按正常页面显示状态。 */
static uint8_t UiExperimentPageClosed(void)
{
  Px4Lite_ModuleId_t module = UiExperimentPageModule();
  return (uint8_t)((s_module_experiment.disabled_mask & (1UL << module)) != 0U);
}

/** @brief 只有模块主页面消耗对应的即时读数刷新时隙，LoRa 沿用通信页时隙。 */
static uint8_t UiHasExperimentReadings(void)
{
  return (uint8_t)(s_current_lvgl_page == DISPLAY_HMI_PAGE_DATA || s_current_lvgl_page == DISPLAY_HMI_PAGE_AIRCRAFT ||
                   s_current_lvgl_page == DISPLAY_HMI_PAGE_BARO || s_current_lvgl_page == DISPLAY_HMI_PAGE_REMOTE_ID);
}

/** @brief 五个模块主页面可在停用时继续展示字段布局。 */
static uint8_t UiIsPrimaryExperimentPage(void)
{
  return (uint8_t)(s_current_lvgl_page == DISPLAY_HMI_PAGE_HIDDEN || UiHasExperimentReadings());
}

/** @brief 在覆盖静态文本前标记全部绑定标签；仅显示任务调用。 */
static void UiMarkTextChanged(const char *text)
{
  uint16_t i;
  for (i = 0U; i < UI_TEXT_SLOT_COUNT; i++) {
    lv_obj_t *obj = (i < UI_LABEL_COUNT) ? s_labels[i] : s_buttons[i - UI_LABEL_COUNT].label;
    if (obj && lv_label_get_text(obj) == text) {
      s_text_pending[i / 8U] |= (uint8_t)(1U << (i % 8U));
    }
  }
}

/**
 * @brief 格式化并比较旧文本，变化时才覆盖并标记；返回值同 snprintf。
 * @param[out] text 静态目标缓冲；其生命周期必须覆盖绑定标签。
 * @param[in] capacity 容量，单位 B，范围 1..UI_ROW_TEXT_LEN，包含结束符。
 * @param[in] format 格式字符串；实参可引用目标旧内容。
 * @note 唯一显示任务使用共用暂存，禁止重入或从 ISR 调用。
 */
static int UiFormat(char *text, size_t capacity, const char *format, ...)
{
  va_list args;
  int length;
  uint16_t i;
  if (!text || !format || !capacity || capacity > sizeof(s_text_work)) { return -1; }
  va_start(args, format);
  length = vsnprintf(s_text_work, capacity, format, args);
  va_end(args);
  if (length < 0) { return length; }
  s_text_work[capacity - 1U] = '\0';
  for (i = 0U; i < UI_TEXT_ROWS; i++) {
    if (text == s_row_text[i]) { s_row_written |= (uint16_t)(1U << i); break; }
  }
  if (strcmp(text, s_text_work) != 0) {
    UiMarkTextChanged(text);
    memcpy(text, s_text_work, strlen(s_text_work) + 1U);
  }
  return length;
}

static void Display_LvglLayout(void);
static void Display_LvglApplyValue(Display_HmiVariableId_t id);
static void Display_LvglUpdateDetails(void);
#if PX4LITE_ENABLE_LOCAL_CAPTURE
static void Display_LvglUpdateInspector(void);
#endif
static void Display_LvglUpdateSerial(void);
/** @brief 显示任务独占的九项计数基线；清屏/切页不修改任何生产计数。 */
typedef struct {
  uint32_t rx_bytes;    /**< RX 字节显示基线。 */
  uint32_t tx_bytes;    /**< 完整 TX 字节显示基线。 */
  uint32_t rx_frames;   /**< 有效 RX 帧显示基线。 */
  uint32_t tx_frames;   /**< 完整 TX 帧显示基线。 */
  uint32_t tx_failures; /**< 发送失败显示基线。 */
  uint32_t frame_errors;/**< MAVLink 校验错误显示基线。 */
  uint32_t uart_errors; /**< UART 错误显示基线。 */
  uint32_t drops;       /**< RX 舍弃字节显示基线。 */
  uint32_t rearm;       /**< 重新挂接失败显示基线。 */
} UiSerialCountBase_t;
static UiSerialCountBase_t s_serial_base;
static uint8_t s_serial_counts_cleared; /**< 1=学生已手动清除显示基线，离页保持。 */
#if BUSINESS_ENABLE_LOCAL_OBSERVATION
static void Display_LvglUpdateObservation(void);
static uint32_t s_observe_due_ms;
#endif
static void Display_LvglUpdateRecording(void);
#if PX4LITE_ENABLE_LOCAL_CAPTURE
/** @brief UI只排队诊断动作，错误不更改生产通信。 */
static void UiCaptureRequest(uint8_t operation, uint8_t source, uint8_t filter)
{
  App_CaptureRequest_t request;
  request.operation=operation; request.source=source; request.filter=filter; request.reserved=0U;
  (void)UiFormat(s_control_feedback,sizeof(s_control_feedback),"%s",App_RequestCapture(&request)==PX4LITE_OK?"Request queued":"Capture busy");
}

/** @brief 复用旧筛选编号，按Auto、全NMEA、全UBX、具体消息轮转，不改生产协议。 */
static uint8_t UiGnssNextFilter(uint8_t current)
{
  static const uint8_t order[10] = {0U,5U,6U,1U,2U,3U,4U,7U,8U,9U};
  uint8_t i;
  for (i=0U;i<10U;i++) { if (order[i]==current) { return order[(i+1U)%10U]; } }
  return 0U;
}

/** @brief GNSS筛选只排队SELECT，执行后由新暂停会话等待显式Start。 */
static void UiGnssCycleFilter(const App_CaptureStatus_t *status)
{
  if (status->pending) { (void)UiFormat(s_control_feedback,sizeof(s_control_feedback),"Capture request pending");return; }
  UiCaptureRequest(PX4LITE_CAPTURE_SELECT,PX4LITE_CAPTURE_GNSS,
    status->source==PX4LITE_CAPTURE_GNSS?UiGnssNextFilter(status->filter):0U);
}

/** @brief 选帧必须经App并核对会话/token/有界长度，不从原帧字节推断协议。 */
static Px4Lite_Result_t UiGnssCopySelection(uint32_t session, uint32_t token)
{
  Px4Lite_Result_t result=App_CopyCapturedGnssFrame(session,token,&s_selected_capture.gnss);
  if (result!=PX4LITE_OK) { return result; }
  if (s_selected_capture.gnss.session_id!=session || s_selected_capture.gnss.token!=token ||
      !s_selected_capture.gnss.length || s_selected_capture.gnss.length>sizeof(s_selected_capture.gnss.bytes)) { return PX4LITE_NOT_READY; }
  return PX4LITE_OK;
}

/** @brief 筛选标签仅表示捕获条件，不能冒充当前实际接收协议。 */
static const char *UiGnssFilterName(uint8_t filter)
{
  static const char * const names[10] = {"Auto","GGA","RMC","GSA","GSV","NMEA all","UBX all","NAV-PVT","NAV-DOP","NAV-SAT"};
  return names[filter<10U?filter:0U];
}

/** @brief 只按App元数据命名消息，禁止在Display解码原帧payload。 */
static const char *UiGnssFrameName(uint8_t protocol, uint8_t message_class, uint32_t message_id, uint8_t nmea_type)
{
  if (protocol==PX4LITE_GNSS_PROTOCOL_NMEA) {
    static const char * const names[5] = {"NMEA Other","NMEA GGA","NMEA RMC","NMEA GSA","NMEA GSV"};
    return names[nmea_type<5U?nmea_type:0U];
  }
  if (protocol==PX4LITE_GNSS_PROTOCOL_UBX) {
    if (message_class==0x01U) {
      if (message_id==0x07U) { return "UBX NAV-PVT"; }
      if (message_id==0x04U) { return "UBX NAV-DOP"; }
      if (message_id==0x35U) { return "UBX NAV-SAT"; }
    }
    if (message_class==0x0AU && message_id==0x04U) { return "UBX MON-VER"; }
    if (message_class==0x05U && message_id==0x01U) { return "UBX ACK-ACK"; }
    if (message_class==0x05U && message_id==0x00U) { return "UBX ACK-NAK"; }
    return "UBX Other";
  }
  return "GNSS Unknown";
}

#endif
#if PX4LITE_ENABLE_LOCAL_CAPTURE
/**
 * @brief 用显示周期毫秒算年龄；仅夹紧最多3s的前向快照，不清零真实陈旧年龄。
 * @details App复制时可能被更高优先级采集任务抢占，源时刻略新于本周期；
 *          uint32差值同时支持回绕，不读取Platform/BSP时钟。
 */
static uint32_t UiGnssAge(uint32_t now_ms, uint32_t source_ms)
{
  uint32_t age=(uint32_t)(now_ms-source_ms);
  if (age>3000U && (uint32_t)(source_ms-now_ms)<=3000U) { return 0U; }
  return age;
}

/** @brief 只用RX源时刻和ready位判断最近3s协议，0ms和uint32回绕均合法。 */
static const char *UiGnssRxProtocol(const App_CaptureStatus_t *status, uint32_t now_ms)
{
  uint8_t recent=0U;
  if ((status->gnss_seen_mask&1U) && UiGnssAge(now_ms,status->last_nmea_ms)<=3000U) { recent|=1U; }
  if ((status->gnss_seen_mask&2U) && UiGnssAge(now_ms,status->last_ubx_ms)<=3000U) { recent|=2U; }
  if (recent==3U) { return "Mixed"; }
  if (recent==1U) { return "NMEA"; }
  if (recent==2U) { return "UBX"; }
  return (status->gnss_seen_mask&3U)?"Stale":"Waiting";
}

#endif
/** @brief 请求结果只表达接受/拒绝；执行事实仍读取操作状态和PWM快照。 */
static void UiControlFeedback(Display_Result_t result)
{
  (void)UiFormat(s_control_feedback, sizeof(s_control_feedback), "%s",
    result == DISPLAY_OK ? "Accepted" : (result == DISPLAY_NOT_READY ? "Not ready / busy" : "Rejected"));
}
static void Display_LvglUpdateAlarms(void);
static void Display_LvglUpdateModules(void);
static void Display_LvglUpdateExperimentModule(Px4Lite_ModuleId_t module);
static void UiUpdateSelfCheckIndicator(uint8_t index);
static void Display_LvglUpdateComm(void);
/** @brief UI 请求只提交应用队列，不直接操作 UART 或 Flash。 */
static void UiLabRequest(Px4Lite_LabOperation_t operation)
{
  Px4Lite_LabRequest_t request;
  memset(&request,0,sizeof(request)); request.operation=operation; request.data=s_comm_data;
  request.interval_ms=s_comm_intervals[s_comm_interval_index]; request.node_id=s_comm_node;
  request.channel=s_comm_channels[s_comm_channel_index];
  if(App_RequestLoraLab(&request)!=PX4LITE_OK) { s_comm_feedback_until_ms=s_last_tick_ms+1500U; }
  else { s_comm_feedback_until_ms=0U; }
}

/** @brief 将原 HMI 状态编码保留为可区分的短状态。 */
static const char *Display_LvglStatusText(uint32_t value)
{
  static const char * const names[] = {"N/A", "STARTING", "ONLINE", "OFFLINE", "DEGRADED", "FAILED", "DISABLED"};
  return (value < 7U) ? names[value] : "N/A";
}
/** @brief 格式化 GNSS 解算等级。 */
static const char *Display_LvglGnssFixText(uint32_t value)
{
  switch (value) {
    case 0U:
    case 1U:
      return "No fix"; /* 无定位 */
    case 2U:
      return "2D fix"; /* 2D定位 */
    case 4U:
      return "DGPS"; /* 差分(字库缺"\xE5""\xB7""\xAE""") */
    case 5U:
      return "RTK-F"; /* RTK 浮动 */
    case 6U:
      return "RTK-X"; /* RTK 固定 */
    case 3U:
      return "3D fix";
    case PX4LITE_GNSS_FIX_UNSPECIFIED:
      return "Position fix";
    default:
      return "N/A";
  }
}

/** @brief 格式化带符号十分位物理量。 */
static void Display_LvglFormatSignedFixed1(char *text, int32_t raw, const char *unit)
{
  uint32_t abs_value;
  const char *sign;

  if (raw < 0) {
    sign      = "-";
    abs_value = (uint32_t)(-raw);
  } else {
    sign      = "";
    abs_value = (uint32_t)raw;
  }
  (void)snprintf(text, DISPLAY_LVGL_VALUE_TEXT_LEN, "%s%lu.%lu%s", sign, (unsigned long)(abs_value / 10U), (unsigned long)(abs_value % 10U), unit);
}

/** @brief 格式化 1e-7 度坐标。 */
static void Display_LvglFormatCoordinate(char *text, int32_t raw)
{
  uint32_t abs_value;
  const char *sign;

  if (raw < 0) {
    sign      = "-";
    abs_value = (uint32_t)(-raw);
  } else {
    sign      = "";
    abs_value = (uint32_t)raw;
  }
  (void)snprintf(text, DISPLAY_LVGL_VALUE_TEXT_LEN, "%s%lu.%07lu", sign, (unsigned long)(abs_value / 10000000U), (unsigned long)(abs_value % 10000000U));
}

/** @brief 格式化姿态请求所属状态机的实际进度。 */
static void Display_LvglFormatAttitudePhase(char *text, uint32_t phase)
{
  uint32_t action = s_values[DISPLAY_HMI_VAR_ATTITUDE_ACTION];
  uint32_t reason = s_values[DISPLAY_HMI_VAR_ATTITUDE_REASON];
  uint32_t progress = s_values[DISPLAY_HMI_VAR_ATTITUDE_PROGRESS];

  if (phase == 255U) {
    (void)snprintf(text, DISPLAY_LVGL_VALUE_TEXT_LEN, "Read only"); /* 远端只读 */
  } else if (phase == PX4LITE_ATTITUDE_REQUESTED) {
    (void)snprintf(text, DISPLAY_LVGL_VALUE_TEXT_LEN, "Accepted"); /* 请求已接受 */
  } else if (phase == PX4LITE_ATTITUDE_WAIT_STILL) {
    (void)snprintf(text, DISPLAY_LVGL_VALUE_TEXT_LEN, "Wait still"); /* 请放稳设备 */
  } else if (phase == PX4LITE_ATTITUDE_COLLECTING) {
    (void)snprintf(text, DISPLAY_LVGL_VALUE_TEXT_LEN, "Collecting %lu%%", (unsigned long)progress); /* 采集中 */
  } else if (phase == PX4LITE_ATTITUDE_SUCCEEDED) {
    if (action == PX4LITE_ATTITUDE_ACTION_BIAS) {
      (void)snprintf(text, DISPLAY_LVGL_VALUE_TEXT_LEN, "BIAS complete"); /* 零偏校准成功 */
    } else if (action == PX4LITE_ATTITUDE_ACTION_ZERO) {
      (void)snprintf(text, DISPLAY_LVGL_VALUE_TEXT_LEN, "ZERO complete"); /* 已设相对零位 */
    } else {
      (void)snprintf(text, DISPLAY_LVGL_VALUE_TEXT_LEN, "RESTORE complete"); /* 已恢复原基准 */
    }
  } else if (phase == PX4LITE_ATTITUDE_FAILED) {
    if (reason == PX4LITE_ATTITUDE_REASON_NO_DATA) {
      (void)snprintf(text, DISPLAY_LVGL_VALUE_TEXT_LEN, "Failed: no attitude"); /* 失败：无姿态数据 */
    } else {
      (void)snprintf(text, DISPLAY_LVGL_VALUE_TEXT_LEN, "Failed: not still"); /* 失败：设备未放稳 */
    }
  } else {
    (void)snprintf(text, DISPLAY_LVGL_VALUE_TEXT_LEN, "%s",
                   (s_values[DISPLAY_HMI_VAR_ATTITUDE_REFERENCE] != 0U) ?
                   "Reference active" : /* 相对零位已启用 */
                   "Idle"); /* 待操作 */
  }
}

/** @brief 格式化已有 HMI 值，保留原单位及控制语义。 */
static void Display_LvglFormatValue(Display_HmiVariableId_t id, uint32_t value, char *text)
{
  uint32_t hh;
  uint32_t mm;
  uint32_t ss;

  if (id >= DISPLAY_HMI_VAR_COUNT) {
    return;
  }

  if (s_value_valid[id] == 0U) {
    const char *unavailable = "N/A";
    if ((id >= DISPLAY_HMI_VAR_MOTOR_TARGET_1) && (id <= DISPLAY_HMI_VAR_MOTOR_TARGET_4)) { unavailable = "Set N/A"; }
    if ((id >= DISPLAY_HMI_VAR_MOTOR_PWM_1) && (id <= DISPLAY_HMI_VAR_MOTOR_PWM_4)) { unavailable = "Out N/A"; }
    if (id == DISPLAY_HMI_VAR_MOTOR_LOCKED) { unavailable = "Lock N/A"; }
    (void)snprintf(text, DISPLAY_LVGL_VALUE_TEXT_LEN, "%s", unavailable);
    return;
  }
  switch (id) {
    case DISPLAY_HMI_VAR_CLOCK_TIME:
    case DISPLAY_HMI_VAR_GNSS_TIME:
      hh = (value / 10000U) % 100U;
      mm = (value / 100U) % 100U;
      ss = value % 100U;
      (void)snprintf(text, DISPLAY_LVGL_VALUE_TEXT_LEN, "%02lu:%02lu:%02lu", (unsigned long)hh, (unsigned long)mm, (unsigned long)ss);
      break;
    case DISPLAY_HMI_VAR_DATE:
      (void)snprintf(text, DISPLAY_LVGL_VALUE_TEXT_LEN, "%04lu-%02lu-%02lu", (unsigned long)(value / 10000U), (unsigned long)((value / 100U) % 100U), (unsigned long)(value % 100U));
      break;
    case DISPLAY_HMI_VAR_UPTIME_MS:
      (void)snprintf(text, DISPLAY_LVGL_VALUE_TEXT_LEN, "%lus", (unsigned long)(value / 1000U));
      break;
    case DISPLAY_HMI_VAR_VIEW_NODE_ID:
      (void)snprintf(text, DISPLAY_LVGL_VALUE_TEXT_LEN, "Node %02lu", (unsigned long)value);
      break;
    case DISPLAY_HMI_VAR_FLIGHT_TIME_S:
      hh = value / 3600U;
      mm = (value / 60U) % 60U;
      ss = value % 60U;
      (void)snprintf(text, DISPLAY_LVGL_VALUE_TEXT_LEN, "%02lu:%02lu:%02lu", (unsigned long)hh, (unsigned long)mm, (unsigned long)ss);
      break;
    case DISPLAY_HMI_VAR_BATTERY_VOLTAGE:
    case DISPLAY_HMI_VAR_MOTOR_BAT_VOLTAGE:
      {
        uint32_t deci_v = (value + 5U) / 10U; /* 0.01V 单位四舍五入到 0.1V，仅保留一位小数 */
        (void)snprintf(text, DISPLAY_LVGL_VALUE_TEXT_LEN, "%lu.%lu""\xE4""\xBC""\x8F", (unsigned long)(deci_v / 10U), (unsigned long)(deci_v % 10U));
      }
      break;
    case DISPLAY_HMI_VAR_BATTERY_CURRENT:
    case DISPLAY_HMI_VAR_MOTOR_BAT_CURRENT:
      /* 0.1A 单位，保留一位小数，单位安。 */
      (void)snprintf(text, DISPLAY_LVGL_VALUE_TEXT_LEN, "%lu.%lu""\xE5""\xAE""\x89", (unsigned long)(value / 10U), (unsigned long)(value % 10U));
      break;
    case DISPLAY_HMI_VAR_BATTERY_PERCENT:
    case DISPLAY_HMI_VAR_MOTOR_BAT_PERCENT:
      (void)snprintf(text, DISPLAY_LVGL_VALUE_TEXT_LEN, "Est. %lu%%", (unsigned long)value);
      break;
    case DISPLAY_HMI_VAR_INPUT_POWER_MW:
      (void)snprintf(text, DISPLAY_LVGL_VALUE_TEXT_LEN, "%.3fW", (double)(int32_t)value / 1000.0);
      break;
    case DISPLAY_HMI_VAR_MOTOR_TARGET_1:
    case DISPLAY_HMI_VAR_MOTOR_TARGET_2:
    case DISPLAY_HMI_VAR_MOTOR_TARGET_3:
    case DISPLAY_HMI_VAR_MOTOR_TARGET_4:

        (void)snprintf(text, DISPLAY_LVGL_VALUE_TEXT_LEN, "Set %lu%%", (unsigned long)value); /* 设 */
      break;
    case DISPLAY_HMI_VAR_MOTOR_PWM_1:
    case DISPLAY_HMI_VAR_MOTOR_PWM_2:
    case DISPLAY_HMI_VAR_MOTOR_PWM_3:
    case DISPLAY_HMI_VAR_MOTOR_PWM_4:
      (void)snprintf(text, DISPLAY_LVGL_VALUE_TEXT_LEN, "Out %lu%%", (unsigned long)value); /* 出 */
      break;
    case DISPLAY_HMI_VAR_MOTOR_CONTROL_MODE:
      (void)snprintf(text, DISPLAY_LVGL_VALUE_TEXT_LEN, "%s",
                     (value == PX4LITE_CONTROL_MODE_DIRECT) ? "Direct" :
                     ((value == PX4LITE_CONTROL_MODE_ATTITUDE_ASSIST) ? "Assist" :
                      "N/A")); /* 直控/姿态辅助/未知 */
      break;
    case DISPLAY_HMI_VAR_MOTOR_OPERATION_STATE:
      switch (value) {
        case PX4LITE_MOTOR_OP_STOPPED: (void)snprintf(text, DISPLAY_LVGL_VALUE_TEXT_LEN, "Stopped"); break;
        case PX4LITE_MOTOR_OP_ESC_PREPARING: (void)snprintf(text, DISPLAY_LVGL_VALUE_TEXT_LEN, "ESC preparing"); break;
        case PX4LITE_MOTOR_OP_MANUAL_RUNNING: (void)snprintf(text, DISPLAY_LVGL_VALUE_TEXT_LEN, "Running"); break;
        case PX4LITE_MOTOR_OP_SYNC_RAMP_UP: (void)snprintf(text, DISPLAY_LVGL_VALUE_TEXT_LEN, "Ramp up"); break;
        case PX4LITE_MOTOR_OP_RAMP_DOWN: (void)snprintf(text, DISPLAY_LVGL_VALUE_TEXT_LEN, "Ramp down"); break;
        case PX4LITE_MOTOR_OP_INHIBITED: (void)snprintf(text, DISPLAY_LVGL_VALUE_TEXT_LEN, "Inhibited"); break;
        case PX4LITE_MOTOR_OP_LOCKED: (void)snprintf(text, DISPLAY_LVGL_VALUE_TEXT_LEN, "Locked"); break;
        default: (void)snprintf(text, DISPLAY_LVGL_VALUE_TEXT_LEN, "N/A"); break;
      }
      break;
    case DISPLAY_HMI_VAR_MOTOR_LOCKED:
      (void)snprintf(text, DISPLAY_LVGL_VALUE_TEXT_LEN, "%s", value ? "LOCKED" : "UNLOCKED");
      break;
    case DISPLAY_HMI_VAR_ATTITUDE_PHASE:
      Display_LvglFormatAttitudePhase(text, value);
      break;
    case DISPLAY_HMI_VAR_GNSS_FIX:
      /* 定位状态显示解算 fix 等级(无定位/2D/3D/差分…)，与自检模块态文字区分开。 */
      (void)snprintf(text, DISPLAY_LVGL_VALUE_TEXT_LEN, "%s", Display_LvglGnssFixText(value));
      break;
    case DISPLAY_HMI_VAR_SELF_CHECK_SD:
      (void)snprintf(text, DISPLAY_LVGL_VALUE_TEXT_LEN, "%s", value == 2U ? "READY" : "NOT READY");
      break;
    case DISPLAY_HMI_VAR_SYSTEM_STATUS:
    case DISPLAY_HMI_VAR_SELF_CHECK_GNSS:
    case DISPLAY_HMI_VAR_SELF_CHECK_MPU6050:
    case DISPLAY_HMI_VAR_SELF_CHECK_BME280:
    case DISPLAY_HMI_VAR_SELF_CHECK_LORA:
    case DISPLAY_HMI_VAR_SELF_CHECK_5GA:
    case DISPLAY_HMI_VAR_SELF_CHECK_REMOTEID:
    case DISPLAY_HMI_VAR_SELF_CHECK_MOTOR:
    case DISPLAY_HMI_VAR_SELF_CHECK_MOTOR_2:
    case DISPLAY_HMI_VAR_SELF_CHECK_MOTOR_3:
    case DISPLAY_HMI_VAR_SELF_CHECK_MOTOR_4:
      (void)snprintf(text, DISPLAY_LVGL_VALUE_TEXT_LEN, "%s", Display_LvglStatusText(value));
      break;
    case DISPLAY_HMI_VAR_GNSS_HDOP:
      (void)snprintf(text, DISPLAY_LVGL_VALUE_TEXT_LEN, "%lu.%02lu", (unsigned long)(value / 100U), (unsigned long)(value % 100U));
      break;
    case DISPLAY_HMI_VAR_LORA_LOSS_RATE:
      (void)snprintf(text, DISPLAY_LVGL_VALUE_TEXT_LEN, "%lu.%lu%%", (unsigned long)(value / 10U), (unsigned long)(value % 10U));
      break;
    case DISPLAY_HMI_VAR_LATITUDE:
    case DISPLAY_HMI_VAR_LONGITUDE:
      Display_LvglFormatCoordinate(text, (int32_t)value);
      break;
    case DISPLAY_HMI_VAR_ALTITUDE:
      {
        int32_t raw = (int32_t)value;
        uint32_t abs_value;
        const char *sign;

        if (raw < 0) {
          sign      = "-";
          abs_value = (uint32_t)(-raw);
        } else {
          sign      = "";
          abs_value = (uint32_t)raw;
        }
        (void)snprintf(text, DISPLAY_LVGL_VALUE_TEXT_LEN, "%s%lu.%03lu""\xE7""\xB1""\xB3", sign, (unsigned long)(abs_value / 1000U), (unsigned long)(abs_value % 1000U));
      }
      break;
    case DISPLAY_HMI_VAR_ROLL:
    case DISPLAY_HMI_VAR_PITCH:
    case DISPLAY_HMI_VAR_YAW:
      Display_LvglFormatSignedFixed1(text, (int16_t)value, "deg");
      break;
    case DISPLAY_HMI_VAR_TEMPERATURE:
      Display_LvglFormatSignedFixed1(text, (int16_t)value, "C");
      break;
    case DISPLAY_HMI_VAR_HUMIDITY:
      (void)snprintf(text, DISPLAY_LVGL_VALUE_TEXT_LEN, "%lu.%lu%%", (unsigned long)(value / 10U), (unsigned long)(value % 10U));
      break;
    case DISPLAY_HMI_VAR_PRESSURE:
      (void)snprintf(text, DISPLAY_LVGL_VALUE_TEXT_LEN, "%lu Pa", (unsigned long)value);
      break;
    case DISPLAY_HMI_VAR_GNSS_SPEED:
      /* 值为地速 cm/s，转 m/s 显示一位小数(此前落到 default 直接打印原始 cm/s 数字)。 */
      (void)snprintf(text, DISPLAY_LVGL_VALUE_TEXT_LEN, "%lu.%lum/s", (unsigned long)(value / 100U), (unsigned long)((value / 10U) % 10U));
      break;
    case DISPLAY_HMI_VAR_SELF_CHECK_ERROR_CODE:
      (void)snprintf(text, DISPLAY_LVGL_VALUE_TEXT_LEN, "%lu", (unsigned long)(value & 0xFFFFU));
      break;
    case DISPLAY_HMI_VAR_ALARM_ACTIVE_MASK:
    case DISPLAY_HMI_VAR_ALARM_ROW1_CODE:
    case DISPLAY_HMI_VAR_ALARM_ROW2_CODE:
    case DISPLAY_HMI_VAR_ALARM_ROW3_CODE:
    case DISPLAY_HMI_VAR_ALARM_ROW4_CODE:
    case DISPLAY_HMI_VAR_ALARM_ROW5_CODE:
      if (value == 0U) {
        (void)snprintf(text, DISPLAY_LVGL_VALUE_TEXT_LEN, "--");
      } else {
        (void)snprintf(text, DISPLAY_LVGL_VALUE_TEXT_LEN, "%lu", (unsigned long)value);
      }
      break;
    default:
      (void)snprintf(text, DISPLAY_LVGL_VALUE_TEXT_LEN, "%lu", (unsigned long)value);
      break;
  }
}

/** @brief 限制百分数到滑块范围。 */
static int32_t Display_LvglClampPercent(uint32_t value)
{
  return (value > 100U) ? 100 : (int32_t)value;
}

/** @brief 仅提交实际触摸变化，不回灌显示值；保留松手补偿。 */
static void Display_LvglMotorSliderEventCb(lv_event_t *event)
{
  lv_event_code_t code;
  lv_obj_t *slider;
  Display_HmiVariableId_t id;
  Display_HmiVariableId_t target_id;
  uint8_t motor_index;
  int32_t value;

  code   = lv_event_get_code(event);
  slider = lv_event_get_target(event);
  id     = (Display_HmiVariableId_t)(uintptr_t)lv_event_get_user_data(event);
  if ((id < DISPLAY_HMI_VAR_MOTOR_PWM_1) || (id > DISPLAY_HMI_VAR_MOTOR_PWM_4)) { return; }
  motor_index = (uint8_t)((uint16_t)id - (uint16_t)DISPLAY_HMI_VAR_MOTOR_PWM_1);
  target_id = (Display_HmiVariableId_t)((uint16_t)DISPLAY_HMI_VAR_MOTOR_TARGET_1 + motor_index);


  if(s_current_lvgl_page==DISPLAY_HMI_PAGE_HIDDEN && s_comm_view==UI_COMM_CONFIG && motor_index==0U) {
    if(code==LV_EVENT_VALUE_CHANGED && !s_control_update_active) {
      value=lv_slider_get_value(slider); s_comm_node=(uint8_t)value;
      if(s_comm_state.running || s_comm_state.pending) { UiLabRequest(PX4LITE_LAB_STOP); }
      s_content_pending = 1U;
    }
    return;
  }
  if (s_current_lvgl_page != DISPLAY_HMI_PAGE_MOTOR || s_layout_requested || s_layout_stage != 0U) { return; }
  if (s_value_valid[target_id] == 0U || App_IsMotorPowerInhibited()) {
    s_motor_slider_dragging[motor_index] = 0U;
    s_motor_touch_valid[motor_index] = 0U;
    return;
  }

  if (code == LV_EVENT_PRESSED) {
    s_motor_slider_dragging[motor_index]   = 1U;
    s_motor_touch_valid[motor_index]       = 0U;
    return;
  }
  if ((code == LV_EVENT_RELEASED) || (code == LV_EVENT_PRESS_LOST)) {
    s_motor_slider_dragging[motor_index] = 0U;
  } else if (code != LV_EVENT_VALUE_CHANGED) {
    return;
  }
  if (s_control_update_active != 0U) { return; }

  if (code == LV_EVENT_VALUE_CHANGED) {
    /* 旋钮被手指移动了：本次位置才是用户的新目标。 */
    value = lv_slider_get_value(slider);
    if (value < 0) { value = 0; }
    if (value > 100) { value = 100; }
    s_motor_touch_value[motor_index] = (uint8_t)value;
    s_motor_touch_valid[motor_index] = 1U;
  } else {
    /* 松手：本次按压期间手指没动过旋钮就什么都不提交，避免把显示值当成新目标。 */
    if (s_motor_touch_valid[motor_index] == 0U) { return; }
    value = (int32_t)s_motor_touch_value[motor_index];
  }

  {
    Display_Result_t result = Display_RequestMotorThrottle(id, (uint16_t)value);
    UiControlFeedback(result);
    if (result != DISPLAY_OK) {
    if ((target_id < DISPLAY_HMI_VAR_COUNT) && (s_value_valid[target_id] != 0U)) {
      s_control_update_active = 1U;
      lv_slider_set_value(slider, Display_LvglClampPercent(s_values[target_id]), LV_ANIM_OFF);
      s_control_update_active = 0U;
    }
    return;
    }
  }

  /* 请求已进入所属控制服务，实际目标以随后发布的快照为准。 */
}

/** @brief 三轴观察值全部有效才可绘制真实姿态，不把缺失值解释为水平姿态。 */
static uint8_t Display_LvglAttitudeValid(void)
{
  return (uint8_t)(s_hud.ready && s_hud.valid);
}

/**
 * @brief 只为姿态页圆圈取得最新显示快照；沿用App API的时效、ZERO与本机选源。
 * @param now_ms 显示服务真实毫秒时间。
 * @details 未完成条带存在时不替换角度；只在旧失效清空后开始完整离屏帧。
 *          准备跨节拍而可见GRAM保持旧圆圈，最后集中呈现；不排队过时角度。
 */
static void Display_LvglHudService(uint32_t now_ms)
{
  Display_LvglHudFrame_t next;
  App_NavigationSnapshot_t nav;
  Px4Lite_Result_t result;
  lv_disp_t *disp;
  float angle;
  lv_area_t co;
  if (!s_workspace_ready || !s_attitude_obj || s_layout_stage ||
      s_current_lvgl_page != DISPLAY_HMI_PAGE_AIRCRAFT) { return; }
  if (s_observation_frozen && s_hud.ready) { return; }
  if (s_hud_polled && (uint32_t)(now_ms-s_hud_poll_ms)<DISPLAY_LVGL_HUD_PERIOD_MS) { return; }
  disp=lv_disp_get_default();
  if (!disp || disp->inv_p != 0U) { return; }
  memset(&next,0,sizeof(next));
  if (s_observation_frozen) {
    /* 首次在冻结状态入页只复用已冻结HMI，不偷读当前传感器测量。 */
    next.valid=(uint8_t)(s_value_valid[DISPLAY_HMI_VAR_ROLL] &&
        s_value_valid[DISPLAY_HMI_VAR_PITCH] && s_value_valid[DISPLAY_HMI_VAR_YAW]);
    next.roll_deg10=(int16_t)s_values[DISPLAY_HMI_VAR_ROLL];
    next.pitch_deg10=(int16_t)s_values[DISPLAY_HMI_VAR_PITCH];
    next.yaw_deg10=(int16_t)s_values[DISPLAY_HMI_VAR_YAW];
  } else {
    result=App_GetDisplayNavigation(&nav,now_ms);
    next.valid=(uint8_t)(result==PX4LITE_OK && (nav.valid_mask&PX4LITE_NAV_VALID_ATTITUDE)!=0U &&
        (uint32_t)(now_ms-nav.attitude_measurement_ms)<=PX4LITE_IMU_MAX_AGE_MS);
    if (next.valid) {
      next.roll_deg10=(int16_t)(nav.roll_deg100/10);
      next.pitch_deg10=(int16_t)(nav.pitch_deg100/10);
      next.yaw_deg10=(int16_t)(nav.yaw_deg100/10);
    }
  }
  s_hud_poll_ms=now_ms;s_hud_polled=1U;
  if (s_hud.ready && next.valid==s_hud.valid &&
      (!next.valid || (next.roll_deg10==s_hud.roll_deg10 && next.pitch_deg10==s_hud.pitch_deg10 && next.yaw_deg10==s_hud.yaw_deg10))) { return; }
  next.ready=1U;
  if (next.valid) {
    angle=((float)next.roll_deg10/10.0f)*HZ_ROLL_SIGN*(float)(M_PI/180.0);
    next.roll_sin=sinf(angle);next.roll_cos=cosf(angle);
    angle=(((float)next.yaw_deg10/10.0f)*HZ_YAW_SIGN+HZ_YAW_OFFSET_DEG)*(float)(M_PI/180.0);
    next.yaw_sin=sinf(angle);next.yaw_cos=cosf(angle);
  } else { next.roll_cos=1.0f;next.yaw_cos=1.0f; }
  s_hud=next;
  lv_obj_get_coords(s_attitude_obj,&co);
  Display_HudPresent_Configure(1U,next.valid,(uint16_t)co.x1,(uint16_t)co.y1,
      (uint16_t)lv_area_get_width(&co),(uint16_t)lv_area_get_height(&co));
  (void)LvPortDisp_BeginHudFrame((uint16_t)co.x1,(uint16_t)co.y1,
      (uint16_t)lv_area_get_width(&co),(uint16_t)lv_area_get_height(&co));
  lv_obj_invalidate(s_attitude_obj);
}

/* 仅姿态仪绘制单元加速，不修改第三方库、其他页面或全工程编译等级。 */
#if defined(__CC_ARM)
#pragma push
#pragma O2
#pragma Otime
#endif

/** @brief 单位向量每次推进固定10°，替代36个刻度各自调用sin/cos；无动态内存。 */
static void Display_LvglHudNextTick(float *dx,float *dy)
{
  float x=*dx*0.984807753f-*dy*0.173648178f;
  *dy=*dy*0.984807753f+*dx*0.173648178f;
  *dx=x;
}

/**
 * @brief 绘制姿态仪；有效时显示真实姿态，无效时保留灰色仪表并标记 NO DATA。
 * @details 只消费显示缓存。灰色几何使用固定中性角度，不修改数值有效位或复用失效测量；
 *          Observe 页面仍由原观察绘制路径接管，不触发采集、解算或控制。
 */
static void Display_LvglHorizonDrawCb(lv_event_t *e)
{
  lv_obj_t *obj = lv_event_get_target(e);
  lv_draw_ctx_t *dc = lv_event_get_draw_ctx(e);
  lv_area_t co;
  lv_area_t fill;
  lv_draw_rect_dsc_t rdsc;
  lv_draw_line_dsc_t ldsc;
  lv_draw_mask_radius_param_t mcirc;
  lv_draw_mask_line_param_t mline;
  lv_point_t pa;
  lv_point_t pb;
  uint8_t attitude_valid;
  lv_coord_t w;
  lv_coord_t h;
  lv_coord_t cx;
  lv_coord_t cy;
  lv_coord_t r_co;
  lv_coord_t r_ci;
  lv_coord_t r;
  float ca;
  float sa;
  float pitch_deg;
  float pitch_px;
  float tx;
  float ty;
  float nx;
  float ny;
  float ox;
  float oy;
  int16_t id_c;
  int16_t id_l;
  uint16_t i;
  static const int8_t ladder[] = {-30, -25, -20, -15, -10, -5, 5, 10, 15, 20, 25, 30};

  if (dc == NULL) {
    return;
  }

#if BUSINESS_ENABLE_LOCAL_OBSERVATION
  if(s_current_lvgl_page==DISPLAY_HMI_PAGE_OBSERVE) { Display_ObservationDraw(obj,dc);return; }
#endif
  attitude_valid = Display_LvglAttitudeValid();
  lv_obj_get_coords(obj, &co);
  w = lv_area_get_width(&co);
  h = lv_area_get_height(&co);
  cx = (lv_coord_t)(co.x1 + (w / 2));
  cy = (lv_coord_t)(co.y1 + (h / 2));
  r_co = (lv_coord_t)((LV_MIN(w, h) / 2) - 3);   /* 罗盘外半径 */
  r_ci = (lv_coord_t)(r_co - 22);                /* 罗盘内半径 = 姿态盘外缘 */
  r = (lv_coord_t)(r_ci - 3);                    /* 姿态盘（天/地）半径 */

  /* 无效时只展示中性示意几何；右侧角度继续由有效位显示 N/A。 */
  pitch_deg = attitude_valid ? ((float)s_hud.pitch_deg10 / 10.0f) * HZ_PITCH_SIGN : 0.0f;
  ca = attitude_valid ? s_hud.roll_cos : 1.0f;
  sa = attitude_valid ? s_hud.roll_sin : 0.0f;
  tx = ca;            /* 地平线切向 */
  ty = sa;
  nx = sa;            /* 指向天空的法向（a=0 时为屏幕上方）*/
  ny = -ca;
  pitch_px = pitch_deg * HZ_PX_PER_DEG;
  ox = (float)cx - (nx * pitch_px);   /* 当前地平线中心，随俯仰平移 */
  oy = (float)cy - (ny * pitch_px);

  fill.x1 = (lv_coord_t)(cx - r);
  fill.y1 = (lv_coord_t)(cy - r);
  fill.x2 = (lv_coord_t)(cx + r);
  fill.y2 = (lv_coord_t)(cy + r);

  /* 圆形遮罩：动态内容全部裁进圆盘 */
  Display_HudMaskRadiusInit(&mcirc,&fill,LV_RADIUS_CIRCLE,false);
  id_c = lv_draw_mask_add(&mcirc, NULL);

  /* 天空铺满圆盘 */
  lv_draw_rect_dsc_init(&rdsc);
  rdsc.bg_opa = LV_OPA_COVER;
  rdsc.bg_color = lv_color_hex(attitude_valid ? 0x2E8BE6 : 0x353535);
  lv_draw_rect(dc, &rdsc, &fill);

  /* 地面：沿地平线加直线遮罩（保留下半侧）后覆盖棕色 */
  {
    lv_coord_t p1x = (lv_coord_t)(ox - (tx * (float)(r + 4)));
    lv_coord_t p1y = (lv_coord_t)(oy - (ty * (float)(r + 4)));
    lv_coord_t p2x = (lv_coord_t)(ox + (tx * (float)(r + 4)));
    lv_coord_t p2y = (lv_coord_t)(oy + (ty * (float)(r + 4)));
    lv_draw_mask_line_points_init(&mline, p1x, p1y, p2x, p2y, LV_DRAW_MASK_LINE_SIDE_BOTTOM);
    id_l = lv_draw_mask_add(&mline, NULL);
    rdsc.bg_color = lv_color_hex(attitude_valid ? 0x8A5A2B : 0x252525);
    lv_draw_rect(dc, &rdsc, &fill);
    lv_draw_mask_remove_id(id_l);
    lv_draw_mask_free_param(&mline);
  }

  /* 地平线（俯仰刻度梯 v=0），整条略粗 */
  lv_draw_line_dsc_init(&ldsc);
  ldsc.opa = LV_OPA_COVER;
  ldsc.color = lv_color_hex(attitude_valid ? 0xFFFFFF : 0x777777);
  ldsc.round_start = 1;
  ldsc.round_end = 1;
  ldsc.width = 3;
  pa.x = (lv_coord_t)(ox - (tx * (float)r));
  pa.y = (lv_coord_t)(oy - (ty * (float)r));
  pb.x = (lv_coord_t)(ox + (tx * (float)r));
  pb.y = (lv_coord_t)(oy + (ty * (float)r));
  lv_draw_line(dc, &ldsc, &pa, &pb);

  /* 其余俯仰刻度线（两段，中间留出飞机符号缺口）*/
  for (i = 0U; i < (uint16_t)(sizeof(ladder) / sizeof(ladder[0])); i++) {
    float k = ((float)ladder[i] - pitch_deg) * HZ_PX_PER_DEG;
    float mx = (float)cx + (nx * k);
    float my = (float)cy + (ny * k);
    float half = ((ladder[i] % 10) == 0) ? 18.0f : 11.0f;
    float gap = 12.0f;

    ldsc.width = ((ladder[i] % 10) == 0) ? 2 : 1;
    pa.x = (lv_coord_t)(mx - (tx * half));
    pa.y = (lv_coord_t)(my - (ty * half));
    pb.x = (lv_coord_t)(mx - (tx * gap));
    pb.y = (lv_coord_t)(my - (ty * gap));
    lv_draw_line(dc, &ldsc, &pa, &pb);
    pa.x = (lv_coord_t)(mx + (tx * gap));
    pa.y = (lv_coord_t)(my + (ty * gap));
    pb.x = (lv_coord_t)(mx + (tx * half));
    pb.y = (lv_coord_t)(my + (ty * half));
    lv_draw_line(dc, &ldsc, &pa, &pb);
  }

  lv_draw_mask_remove_id(id_c);
  Display_HudMaskRadiusFree(&mcirc);

  /* ===== 固定层（不裁剪）===== */
  /* 姿态盘外缘细圈 */
  {
    lv_draw_arc_dsc_t adsc;
    lv_point_t ctr;
    ctr.x = cx;
    ctr.y = cy;
    lv_draw_arc_dsc_init(&adsc);
    adsc.opa = LV_OPA_COVER;
    adsc.color = lv_color_hex(attitude_valid ? 0x33485C : 0x505050);
    adsc.width = 2;
    Display_HudDrawFullRing(dc,&adsc,&ctr,r_ci);
  }

  /* 外圈指南针：底环 + 刻度 + 方位字母，随航向旋转（航向朝上）。
     字母直立绘制（LVGL 无法旋转字形），随罗盘平移，常见于嵌入式罗盘。 */
  {
    lv_draw_arc_dsc_t bandsc;
    lv_draw_line_dsc_t tdsc;
    lv_draw_label_dsc_t txtdsc;
    lv_point_t ctr;
    static const int16_t card_deg[4] = {0, 90, 180, 270};
    static const char *const card_txt[4] = {"N", "E", "S", "W"};
    float yaw_sin = attitude_valid ? s_hud.yaw_sin : 0.0f;
    float yaw_cos = attitude_valid ? s_hud.yaw_cos : 1.0f;
    float dxx = -yaw_sin;
    float dyy = -yaw_cos;
    float r_mid = ((float)r_co + (float)r_ci) / 2.0f;
    int16_t d;
    uint16_t c;

    ctr.x = cx;
    ctr.y = cy;
    lv_draw_arc_dsc_init(&bandsc);
    bandsc.opa = LV_OPA_COVER;
    bandsc.color = lv_color_hex(attitude_valid ? 0x101D29 : 0x202020);
    bandsc.width = (lv_coord_t)(r_co - r_ci);
    Display_HudDrawFullRing(dc,&bandsc,&ctr,(uint16_t)r_mid);

    lv_draw_line_dsc_init(&tdsc);
    tdsc.opa = LV_OPA_COVER;
    tdsc.color = lv_color_hex(attitude_valid ? 0xC8D6E2 : 0x707070);
    for (d = 0; d < 360; d = (int16_t)(d + 10)) {
      float tlen = ((d % 30) == 0) ? 9.0f : 5.0f;

      tdsc.width = ((d % 90) == 0) ? 2 : 1;
      pa.x = (lv_coord_t)((float)cx + (dxx * (float)r_co));
      pa.y = (lv_coord_t)((float)cy + (dyy * (float)r_co));
      pb.x = (lv_coord_t)((float)cx + (dxx * ((float)r_co - tlen)));
      pb.y = (lv_coord_t)((float)cy + (dyy * ((float)r_co - tlen)));
      lv_draw_line(dc, &tdsc, &pa, &pb);
      Display_LvglHudNextTick(&dxx,&dyy);
    }

    lv_draw_label_dsc_init(&txtdsc);
    txtdsc.opa = LV_OPA_COVER;
    txtdsc.font = &display_lvgl_numeric_14;
    txtdsc.align = LV_TEXT_ALIGN_CENTER;
    for (c = 0U; c < 4U; c++) {
      float card_x = (c==0U) ? -yaw_sin : (c==1U) ? yaw_cos : (c==2U) ? yaw_sin : -yaw_cos;
      float card_y = (c==0U) ? -yaw_cos : (c==1U) ? -yaw_sin : (c==2U) ? yaw_cos : yaw_sin;
      lv_coord_t lx = (lv_coord_t)((float)cx + (card_x * r_mid));
      lv_coord_t ly = (lv_coord_t)((float)cy + (card_y * r_mid));
      lv_area_t la;

      txtdsc.color = (card_deg[c] == 0) ? lv_color_hex(attitude_valid ? 0xF2C14E : 0x909090) : lv_color_hex(attitude_valid ? 0xDCE8F2 : 0x808080);
      la.x1 = (lv_coord_t)(lx - 8);
      la.y1 = (lv_coord_t)(ly - 9);
      la.x2 = (lv_coord_t)(lx + 8);
      la.y2 = (lv_coord_t)(ly + 9);
      lv_draw_label(dc, &txtdsc, &la, card_txt[c], NULL);
    }
  }

  /* 顶部固定航向指针：指向罗盘当前航向位（航向朝上） */
  {
    lv_draw_rect_dsc_t tdsc;
    lv_point_t tri[3];
    lv_draw_rect_dsc_init(&tdsc);
    tdsc.bg_opa = LV_OPA_COVER;
    tdsc.bg_color = lv_color_hex(attitude_valid ? 0xF2C14E : 0x909090);
    tri[0].x = cx;
    tri[0].y = (lv_coord_t)(cy - r_ci + 1);
    tri[1].x = (lv_coord_t)(cx - 6);
    tri[1].y = (lv_coord_t)(cy - r_co + 2);
    tri[2].x = (lv_coord_t)(cx + 6);
    tri[2].y = (lv_coord_t)(cy - r_co + 2);
    lv_draw_polygon(dc, &tdsc, tri, 3);
  }

  /* 固定飞机符号：黄色双翼 + 翼端下折 + 中心点 */
  {
    lv_draw_rect_dsc_t ddsc;
    lv_area_t da;
    lv_draw_line_dsc_init(&ldsc);
    ldsc.opa = LV_OPA_COVER;
    ldsc.color = lv_color_hex(attitude_valid ? 0xFFC400 : 0x909090);
    ldsc.width = 4;
    ldsc.round_start = 1;
    ldsc.round_end = 1;
    pa.x = (lv_coord_t)(cx - 46);
    pa.y = cy;
    pb.x = (lv_coord_t)(cx - 14);
    pb.y = cy;
    lv_draw_line(dc, &ldsc, &pa, &pb);
    pa.x = (lv_coord_t)(cx - 14);
    pa.y = cy;
    pb.x = (lv_coord_t)(cx - 14);
    pb.y = (lv_coord_t)(cy + 8);
    lv_draw_line(dc, &ldsc, &pa, &pb);
    pa.x = (lv_coord_t)(cx + 14);
    pa.y = cy;
    pb.x = (lv_coord_t)(cx + 46);
    pb.y = cy;
    lv_draw_line(dc, &ldsc, &pa, &pb);
    pa.x = (lv_coord_t)(cx + 14);
    pa.y = cy;
    pb.x = (lv_coord_t)(cx + 14);
    pb.y = (lv_coord_t)(cy + 8);
    lv_draw_line(dc, &ldsc, &pa, &pb);
    lv_draw_rect_dsc_init(&ddsc);
    ddsc.bg_opa = LV_OPA_COVER;
    ddsc.bg_color = lv_color_hex(attitude_valid ? 0xFFC400 : 0x909090);
    ddsc.radius = LV_RADIUS_CIRCLE;
    da.x1 = (lv_coord_t)(cx - 3);
    da.y1 = (lv_coord_t)(cy - 3);
    da.x2 = (lv_coord_t)(cx + 3);
    da.y2 = (lv_coord_t)(cy + 3);
    lv_draw_rect(dc, &ddsc, &da);
  }

  if (attitude_valid == 0U && (s_module_experiment.disabled_mask & (1UL << PX4LITE_MODULE_IMU)) == 0U) {
    lv_draw_label_dsc_t text_dsc;
    /* 复用本次绘制描述符和固定字体，不新增 LVGL 对象、持久缓冲或动态分配。 */
    fill.x1 = (lv_coord_t)(cx - 47); fill.x2 = (lv_coord_t)(cx + 47);
    fill.y1 = (lv_coord_t)(cy + 30); fill.y2 = (lv_coord_t)(cy + 49);
    lv_draw_rect_dsc_init(&rdsc);
    rdsc.bg_opa = LV_OPA_COVER;
    rdsc.bg_color = lv_color_hex(0x252525);
    rdsc.radius = 4;
    lv_draw_rect(dc, &rdsc, &fill);
    lv_draw_label_dsc_init(&text_dsc);
    text_dsc.opa = LV_OPA_COVER;
    text_dsc.font = &display_lvgl_numeric_14;
    text_dsc.color = lv_color_hex(0xBDBDBD);
    text_dsc.align = LV_TEXT_ALIGN_CENTER;
    lv_draw_label(dc, &text_dsc, &fill, "NO DATA", NULL);
  }
}

#if defined(__CC_ARM)
#pragma pop
#endif

/** @brief 给固定对象预置所有会修改的局部属性；运行期只更新已有属性。 */
static void UiInitGeometry(lv_obj_t *obj)
{
  lv_obj_set_pos(obj, 0, 0);
  lv_obj_set_size(obj, 10, 10);
  lv_obj_clear_flag(obj, LV_OBJ_FLAG_SCROLLABLE);
  lv_obj_add_flag(obj, LV_OBJ_FLAG_HIDDEN);
}

/** @brief 强制重新绑定文字；已判新数值、直接编码文本及布局复用可调用。 */
static void UiTextForce(lv_obj_t *obj, const char *text)
{
  if (obj) {
    uintptr_t slot = (uintptr_t)lv_obj_get_user_data(obj);
    lv_label_set_text_static(obj, text);
    if (slot && slot <= UI_TEXT_SLOT_COUNT) {
      slot--;
      s_text_pending[slot / 8U] &= (uint8_t)~(1U << (slot % 8U));
    }
  }
}

/** @brief 固定标签仅在重新绑定或内容标脏时重算；可变缓冲须经 UiFormat 写入。 */
static void UiText(lv_obj_t *obj, const char *text)
{
  uintptr_t slot;
  if (!obj) { return; }
  slot = (uintptr_t)lv_obj_get_user_data(obj);
  if (slot && slot <= UI_TEXT_SLOT_COUNT && lv_label_get_text(obj) == text &&
      !(s_text_pending[(slot - 1U) / 8U] & (1U << ((slot - 1U) % 8U)))) { return; }
  UiTextForce(obj, text);
}

/** @brief 补齐本轮未填行并提交；fallback 保持页面原有空白或 N/A 语义。 */
static void UiRowsFinish(uint8_t count, const char *fallback)
{
  uint8_t i;
  for (i = 0U; i < count && i < UI_TEXT_ROWS; i++) {
    if (!(s_row_written & (1U << i))) { (void)UiFormat(s_row_text[i], UI_ROW_TEXT_LEN, "%s", fallback); }
    UiText(s_row_labels[i], s_row_text[i]);
  }
}

#if PX4LITE_ENABLE_LOCAL_CAPTURE
/** @brief 将最多16个原始字节转为一行静态文本，不提前覆盖旧标签内容。 */
static void UiRawLine(uint8_t row, uint16_t offset, const uint8_t *bytes, uint16_t length, uint8_t ascii)
{
  char text[64];
  uint16_t used = 0U;
  uint8_t i;
  if (row >= UI_TEXT_ROWS) { return; }
  if (!ascii) { used = (uint16_t)snprintf(text, sizeof(text), "%03u:", (unsigned int)offset); }
  for (i = 0U; i < 16U && offset + i < length; i++) {
    uint8_t ch = bytes[offset + i];
    if (!ascii) { used += (uint16_t)snprintf(text + used, sizeof(text) - used, " %02X", (unsigned int)ch); }
    else if (ch == '\r' || ch == '\n') { text[used++] = '\\'; text[used++] = ch == '\r' ? 'r' : 'n'; }
    else { text[used++] = (char)((ch >= 32U && ch < 127U) ? ch : '.'); }
  }
  text[used] = '\0';
  (void)UiFormat(s_row_text[row], UI_ROW_TEXT_LEN, "%s", text);
}
#endif

/** @brief 空队列只检查位图，不逐个访问72个数值及微秒时钟。 */
static uint8_t UiValuesPending(void)
{
  uint16_t i;
  for (i = 0U; i < sizeof(s_value_pending); i++) { if (s_value_pending[i]) { return 1U; } }
  return 0U;
}

/** @brief 从启动池取标签；全部标签平铺于同一父对象，不重建父子关系。 */
static lv_obj_t *UiLabel(const char *text, lv_coord_t x, lv_coord_t y, lv_coord_t w,
                         const lv_font_t *font, uint32_t color)
{
  lv_obj_t *obj;
  if (s_label_used >= UI_LABEL_COUNT) { return 0; }
  obj = s_labels[s_label_used++];
  lv_obj_set_pos(obj, x, y);
  lv_obj_set_size(obj, w, 22);
  lv_obj_set_style_text_font(obj, Display_LvglNumericFont(font), 0);
  lv_obj_set_style_text_color(obj, lv_color_hex(color), 0);
  UiText(obj, text);
  lv_obj_clear_flag(obj, LV_OBJ_FLAG_HIDDEN);
  return obj;
}

/** @brief 绑定一个 HMI 数值，未知值可见为 N/A。 */
static void UiValue(Display_HmiVariableId_t id, lv_coord_t x, lv_coord_t y, lv_coord_t w)
{
  Display_LvglFormatValue(id, s_values[id], s_value_slots[id].text);
  s_value_slots[id].label = UiLabel(s_value_slots[id].text, x, y, w, &display_lvgl_font_zh_16, UI_COLOR_TEXT);
}

/** @brief 创建无副作用的数据行；数值与说明使用独立标签。 */
static void UiValueRow(Display_HmiVariableId_t id, const char *name, lv_coord_t x, lv_coord_t y, lv_coord_t gap)
{
  (void)UiLabel(name, x, y, gap - 4, &display_lvgl_font_zh_16, UI_COLOR_MUTED);
  UiValue(id, x + gap, y, 180);
}

/** @brief 用现有标签池展示当前页的主要读数，复用 HMI 变量的有效性和增量更新。 */
static void UiMainReading(Display_HmiVariableId_t id, const char *name, lv_coord_t x, lv_coord_t y, lv_coord_t width)
{
  lv_obj_t *value;
  (void)UiLabel(name, x, y, width, &lv_font_montserrat_14, UI_COLOR_MUTED);
  Display_LvglFormatValue(id, s_values[id], s_value_slots[id].text);
  value = UiLabel(s_value_slots[id].text, x, y + 23, width, &lv_font_montserrat_24, UI_COLOR_TEXT);
  s_value_slots[id].label = value;
  if (value) { lv_obj_set_height(value, 32); }
}

/** @brief 重排共享背景，不创建卡片标题或新对象。 */
static void UiPanel(uint8_t index, lv_coord_t x, lv_coord_t y, lv_coord_t w, lv_coord_t h)
{
  lv_obj_set_pos(s_panels[index], x, y);
  lv_obj_set_size(s_panels[index], w, h);
  lv_obj_clear_flag(s_panels[index], LV_OBJ_FLAG_HIDDEN);
}

/** @brief 从固定按钮池取一个动作；回调终生不变。 */
static UiButton_t *UiButton(const char *title, lv_coord_t x, lv_coord_t y, lv_coord_t w,
                            lv_coord_t h, UiAction_t action, uint16_t argument, uint32_t color)
{
  UiButton_t *button;
  if (s_button_used >= UI_BUTTON_COUNT) { return 0; }
  button = &s_buttons[s_button_used++];
  button->action = action;
  button->argument = argument;
  lv_obj_clear_state(button->obj, LV_STATE_DISABLED);
  lv_obj_set_pos(button->obj, x, y);
  lv_obj_set_size(button->obj, w, h);
  lv_obj_set_style_bg_color(button->obj, lv_color_hex(color), 0);
  UiText(button->label, title);
  lv_obj_clear_flag(button->obj, LV_OBJ_FLAG_HIDDEN);
  return button;
}

/** @brief 将本机锁状态缓存投影为按钮动作；未知状态不可操作。 */
static uint8_t UiMotorLockTarget(uint8_t *locked)
{
  if (!locked || !s_value_valid[DISPLAY_HMI_VAR_MOTOR_LOCKED] || s_values[DISPLAY_HMI_VAR_MOTOR_LOCKED] > 1U) { return 0U; }
  *locked = s_values[DISPLAY_HMI_VAR_MOTOR_LOCKED] ? 0U : 1U;
  return 1U;
}

/** @brief 从本机实际目标生成单步命令；使用PWM命令入口编号，绝不把显示TARGET编号当命令。 */
static Display_Result_t UiMotorStepRequest(uint8_t motor_index, uint16_t increment)
{
  App_MotorSnapshot_t motor;
  int32_t target;
  if ((motor_index >= 4U) || (increment > 1U)) { return DISPLAY_ERROR; }
  if (App_CopyMotor(&motor, s_last_tick_ms) != PX4LITE_OK) { return DISPLAY_NOT_READY; }
  target = (int32_t)motor.base_percent[motor_index] + (increment ? 1 : -1);
  if (target < 0) { target = 0; }
  if (target > 100) { target = 100; }
  return Display_RequestMotorThrottle((Display_HmiVariableId_t)(DISPLAY_HMI_VAR_MOTOR_PWM_1 + motor_index), (uint16_t)target);
}

/** @brief 主电机页和电机详情页都允许输入油门。 */
static uint8_t UiMotorInputPage(void)
{
  return (uint8_t)(s_current_lvgl_page == DISPLAY_HMI_PAGE_MOTOR ||
    (s_current_lvgl_page == DISPLAY_HMI_PAGE_DETAILS && s_details_kind == UI_DETAILS_MOTOR));
}

/** @brief 切页可先于预算化布局完成，旧控件在此期间不能提交电机命令。 */
static uint8_t UiMotorInputReady(void)
{
  return (uint8_t)(UiMotorInputPage() && !s_layout_requested && s_layout_stage == 0U);
}

/** @brief 当前手指抬起前不接收下一次操作；重排和中止拖动使用同一路径。 */
static void UiCancelActiveTouch(void)
{
  lv_indev_t *indev = lv_indev_get_next(0);
  s_motor_lock_touch_target = UI_MOTOR_LOCK_TOUCH_NONE;
  while (indev != 0) {
    lv_indev_reset(indev, 0);
    lv_indev_wait_release(indev);
    indev = lv_indev_get_next(indev);
  }
}

/** @brief 按下时绑定按钮动作，松手时确认本机锁状态没有改变其含义。 */
static void UiMotorLockTouch(const UiButton_t *button, lv_event_code_t code)
{
  uint8_t target;
  uint8_t projected;
  uint8_t locked;
  if (code == LV_EVENT_PRESS_LOST) {
    s_motor_lock_touch_target = UI_MOTOR_LOCK_TOUCH_NONE;
    return;
  }
  if (code != LV_EVENT_PRESSED && code != LV_EVENT_CLICKED) { return; }

  target = code == LV_EVENT_PRESSED ? (uint8_t)button->argument : s_motor_lock_touch_target;
  s_motor_lock_touch_target = UI_MOTOR_LOCK_TOUCH_NONE;
  if (!UiMotorInputReady() || target > 1U ||
      !UiMotorLockTarget(&projected) || projected != target ||
      (code == LV_EVENT_PRESSED && target == 0U &&
       App_GetMotorStopSequence(&s_motor_unlock_touch_stop_sequence) != PX4LITE_OK) ||
      App_GetMotorLocked(&locked) != PX4LITE_OK || locked != (uint8_t)(1U - target) ||
      (target == 0U && App_IsMotorPowerInhibited())) { return; }

  if (code == LV_EVENT_PRESSED) { s_motor_lock_touch_target = target; }
  else if (target == 0U) { UiControlFeedback(Display_RequestMotorUnlock(s_motor_unlock_touch_stop_sequence)); }
  else { UiControlFeedback(Display_RequestMotorLocked(target)); }
}

/** @brief 只投影人工锁和控制层供电门禁，急停、缓降和主动上锁保持可操作。 */
static void UiMotorLockControls(void)
{
  uint8_t target = 1U;
  uint8_t ready;
  uint8_t blocked;
  uint8_t i;
  if (!UiMotorInputPage()) { return; }
  s_motor_power_inhibited = App_IsMotorPowerInhibited();
  ready = UiMotorLockTarget(&target);
  blocked = (uint8_t)(!ready || target == 0U || s_motor_power_inhibited);
  for (i = 0U; i < s_button_used; i++) {
    UiButton_t *button = &s_buttons[i];
    if (button->action == UI_ACTION_MOTOR_LOCK) {
      button->argument = ready ? target : UI_MOTOR_LOCK_TOUCH_NONE;
      UiText(button->label, ready ? (target ? "Lock" : "Unlock") : "Lock N/A");
      if (ready && (target || !s_motor_power_inhibited)) { lv_obj_clear_state(button->obj, LV_STATE_DISABLED); }
      else { lv_obj_add_state(button->obj, LV_STATE_DISABLED); }
    } else if (button->action == UI_ACTION_RAMP || button->action == UI_ACTION_MOTOR_STEP) {
      if (blocked) { lv_obj_add_state(button->obj, LV_STATE_DISABLED); }
      else { lv_obj_clear_state(button->obj, LV_STATE_DISABLED); }
    }
  }
  if (s_current_lvgl_page != DISPLAY_HMI_PAGE_MOTOR) { return; }
  for (i = 0U; i < 4U; i++) {
    if (blocked) {
      uint8_t dragging = s_motor_slider_dragging[i];
      s_motor_slider_dragging[i] = s_motor_touch_valid[i] = 0U;
      lv_obj_add_state(s_motor_pwm_bars[i], LV_STATE_DISABLED);
      if (dragging) {
        Display_HmiVariableId_t target_id = (Display_HmiVariableId_t)(DISPLAY_HMI_VAR_MOTOR_TARGET_1 + i);
        /* 已按住的滑杆锁定指针，仅禁用对象不能结束控件内部的拖动。 */
        (void)lv_event_send(s_motor_pwm_bars[i], LV_EVENT_PRESS_LOST, 0);
        UiCancelActiveTouch();
        if (s_value_valid[target_id]) {
          s_control_update_active = 1U;
          lv_slider_set_value(s_motor_pwm_bars[i], Display_LvglClampPercent(s_values[target_id]), LV_ANIM_OFF);
          s_control_update_active = 0U;
        }
      }
    } else { lv_obj_clear_state(s_motor_pwm_bars[i], LV_STATE_DISABLED); }
  }
}

/** @brief 返回真实模块状态文字，不把未知值作为故障或在线。 */
static const char *UiModuleState(Px4Lite_State_t state)
{
  switch (state) {
    case PX4LITE_STATE_STARTING: return "STARTING";
    case PX4LITE_STATE_ONLINE: return "ONLINE";
    case PX4LITE_STATE_DEGRADED: return "DEGRADED";
    case PX4LITE_STATE_OFFLINE: return "OFFLINE";
    case PX4LITE_STATE_FAILED: return "FAILED";
    case PX4LITE_STATE_DISABLED: return "DISABLED";
    default: return "N/A";
  }
}

/** @brief 严重度文字与颜色双通道表达，ERROR 包含更高严重度。 */
static const char *UiSeverity(uint8_t severity)
{
  return (severity >= PX4LITE_SEVERITY_ERROR) ? "ERROR" :
         ((severity == PX4LITE_SEVERITY_WARNING) ? "WARN" : "INFO");
}

/** @brief 提交页面请求；二级页面归属最后一个主入口。 */
static void UiRequestPage(Display_HmiPage_t page)
{
  s_requested_page = page;
  s_page_change_requested = 1U;
}

/** @brief 清空跨停采再启动的显示缓存，等待后续正常快照刷新。 */
static void UiInvalidateExperimentValues(uint32_t changed)
{
  if (changed & (1UL << PX4LITE_MODULE_GNSS)) {
    static const Display_HmiVariableId_t fields[] = {
      DISPLAY_HMI_VAR_GNSS_FIX, DISPLAY_HMI_VAR_GNSS_SAT_COUNT, DISPLAY_HMI_VAR_GNSS_HDOP,
      DISPLAY_HMI_VAR_GNSS_SPEED, DISPLAY_HMI_VAR_LATITUDE, DISPLAY_HMI_VAR_LONGITUDE,
      DISPLAY_HMI_VAR_ALTITUDE, DISPLAY_HMI_VAR_GNSS_TIME
    };
    unsigned int i;
    for (i = 0U; i < sizeof(fields) / sizeof(fields[0]); i++) { (void)Display_LvglInvalidateValue(fields[i]); }
  }
  if (changed & (1UL << PX4LITE_MODULE_IMU)) {
    (void)Display_LvglInvalidateValue(DISPLAY_HMI_VAR_ROLL);
    (void)Display_LvglInvalidateValue(DISPLAY_HMI_VAR_PITCH);
    (void)Display_LvglInvalidateValue(DISPLAY_HMI_VAR_YAW);
  }
  if (changed & (1UL << PX4LITE_MODULE_BARO)) {
    (void)Display_LvglInvalidateValue(DISPLAY_HMI_VAR_PRESSURE);
    (void)Display_LvglInvalidateValue(DISPLAY_HMI_VAR_TEMPERATURE);
    (void)Display_LvglInvalidateValue(DISPLAY_HMI_VAR_HUMIDITY);
  }
}

/** @brief 显示所有者消费已受理的请求；关闭只重排所属页，开启定位到主页面。 */
static void UiApplyExperimentDisplay(const App_ModuleExperimentDisplay_t *snapshot)
{
  uint32_t changed = snapshot->disabled_mask ^ s_module_experiment.disabled_mask;
  uint8_t request = (uint8_t)(snapshot->page_sequence != 0U && snapshot->page_sequence != s_module_experiment.page_sequence);
  unsigned int i;

  s_module_experiment = *snapshot;
  if (changed != 0U) {
    UiInvalidateExperimentValues(changed);
    if (s_current_lvgl_page == DISPLAY_HMI_PAGE_SELF_CHECK &&
        (changed & UI_MODULE_OPEN_MASK & UI_SELF_CHECK_MODULE_LINKS) != 0U) {
      s_layout_requested = 1U;
    }
    if ((changed & (1UL << UiExperimentPageModule())) != 0U) {
      s_layout_requested = 1U;
      s_observation_frozen = 0U;
      if (s_current_lvgl_page == DISPLAY_HMI_PAGE_AIRCRAFT) {
        LvPortDisp_AbortHudFrame();
        s_hud.ready = s_hud_polled = 0U;
      }
#if PX4LITE_ENABLE_LOCAL_CAPTURE
      if (s_current_lvgl_page == DISPLAY_HMI_PAGE_NMEA) {
        s_capture_desired_source = 255U;
        s_capture_pause_on_exit = 1U;
      }
#endif
    }
  }
  if (!request) { return; }
  for (i = 0U; i < sizeof(s_experiment_pages) / sizeof(s_experiment_pages[0]); i++) {
    if (s_experiment_pages[i].module == snapshot->page_module) {
      s_observation_frozen = 0U;
      s_page_change_requested = 0U;
      if (snapshot->page_module == PX4LITE_MODULE_LORA) { s_comm_view = UI_COMM_LOCAL; }
      (void)Display_SetHmiPage(s_experiment_pages[i].page);
      break;
    }
  }
}

/** @brief 固定按钮统一分发；导航、冻结和日志浏览不会产生控制请求。 */
static void UiButtonEvent(lv_event_t *event)
{
  UiButton_t *button = (UiButton_t *)lv_event_get_user_data(event);
  lv_event_code_t code = lv_event_get_code(event);
  if (button == 0) { return; }
  if (button->action == UI_ACTION_ESTOP) {
    if (code == LV_EVENT_PRESSED) {
      s_motor_lock_touch_target = UI_MOTOR_LOCK_TOUCH_NONE;
      UiControlFeedback(Display_RequestMotorEmergencyStop());
    }
    return;
  }
  if (button->action == UI_ACTION_MOTOR_LOCK) {
    UiMotorLockTouch(button, code);
    return;
  }
  if (code != LV_EVENT_CLICKED) { return; }
  switch (button->action) {
    case UI_ACTION_PAGE:
    case UI_ACTION_BACK:
#if PX4LITE_ENABLE_LOCAL_CAPTURE
      s_capture_desired_source = 255U;
#endif
      UiRequestPage(button->action == UI_ACTION_BACK ? s_primary_page : (Display_HmiPage_t)button->argument);
      break;
#if PX4LITE_ENABLE_LOCAL_CAPTURE
    case UI_ACTION_SERIAL_CAPTURE:
      s_capture_desired_source = PX4LITE_CAPTURE_RPI_RX;
      UiRequestPage(DISPLAY_HMI_PAGE_INSPECTOR);
      break;
#endif
    case UI_ACTION_MODULE_OPEN:
      if (App_RequestModuleOpen((Px4Lite_ModuleId_t)button->argument) == PX4LITE_OK) {
        UiText(button->label, "\xE6\xAD\xA3\xE5\x9C\xA8\xE5\xBC\x80\xE5\x90\xAF"); /* 正在开启 */
      } else {
        UiText(button->label, "\xE5\xBC\x80\xE5\x90\xAF\xE5\xA4\xB1\xE8\xB4\xA5"); /* 开启失败 */
      }
      break;
    case UI_ACTION_FREEZE:
      s_observation_frozen = (s_observation_frozen == 0U) ? 1U : 0U;
      UiText(button->label, s_observation_frozen ? "Resume" : "Freeze");
      UiText(s_freeze_label, s_observation_frozen ? "FROZEN" : "local");
      break;
    case UI_ACTION_ALARM_NEXT:
      s_alarm_offset = ((uint16_t)s_alarm_offset + 5U < s_alarm_count) ? (uint8_t)(s_alarm_offset + 5U) : 0U;
      Display_LvglUpdateAlarms(); break;
    case UI_ACTION_DIAG_NEXT:
      if (s_diag_view == 0U) {
        if ((uint16_t)s_diag_offset + 6U < PX4LITE_MODULE_COUNT) { s_diag_offset += 6U; }
        else { s_diag_offset = 0U; s_diag_view = 1U; }
      } else if (s_diag_view == 1U) { s_diag_view = 2U; s_diag_offset = 0U; }
      else {
        App_RuntimeSnapshot_t runtime;
        (void)App_CopyRuntimeStats(&runtime, s_last_tick_ms);
        if ((uint16_t)s_diag_offset + 6U < runtime.task_count) { s_diag_offset += 6U; }
        else { s_diag_offset = 0U; s_diag_view = 0U; }
      }
      Display_LvglUpdateModules(); break;
    case UI_ACTION_COMM_VIEW:
      s_comm_view=(uint8_t)((s_comm_view+1U)%UI_COMM_VIEW_COUNT); s_layout_requested=1U; break;
    case UI_ACTION_LAB_DATA:
      s_comm_data=(Px4Lite_LabData_t)(((uint8_t)s_comm_data+1U)%4U); UiLabRequest(PX4LITE_LAB_EDIT); s_layout_requested=1U; break;
    case UI_ACTION_LAB_INTERVAL:
      s_comm_interval_index=(uint8_t)((s_comm_interval_index+1U)%4U); UiLabRequest(PX4LITE_LAB_EDIT); s_layout_requested=1U; break;
    case UI_ACTION_CHANNEL:
      s_comm_channel_index=(uint8_t)((s_comm_channel_index+1U)%4U);
      if(s_comm_state.running || s_comm_state.pending) { UiLabRequest(PX4LITE_LAB_STOP); }
      s_layout_requested=1U; break;
    case UI_ACTION_LAB_COMMAND: UiLabRequest((Px4Lite_LabOperation_t)button->argument); s_content_pending = 1U; break;
    case UI_ACTION_DETAILS_NEXT:
      s_details_kind = (uint8_t)((s_details_kind + 1U) % UI_DETAILS_COUNT);
      s_layout_requested = 1U; break;
    case UI_ACTION_MOTOR_CHANNEL:
      s_motor_selected = (uint8_t)((s_motor_selected + 1U) % 4U); s_content_pending = 1U; break;
    case UI_ACTION_MOTOR_STEP:
      if (!UiMotorInputReady()) { break; }
      UiControlFeedback(UiMotorStepRequest(s_motor_selected, button->argument));
      s_content_pending = 1U;
      break;
#if PX4LITE_ENABLE_LOCAL_CAPTURE
    case UI_ACTION_CAPTURE_SOURCE:
    case UI_ACTION_CAPTURE_RUN:
    case UI_ACTION_CAPTURE_CLEAR:
      {
        App_CaptureStatus_t status;
        memset(&status,0,sizeof(status));
        if (App_CopyCaptureStatus(&status)!=PX4LITE_OK) {
          (void)UiFormat(s_control_feedback,sizeof(s_control_feedback),"Capture unavailable");s_content_pending=1U;break;
        }
        if (button->action==UI_ACTION_CAPTURE_SOURCE) {
          if (s_current_lvgl_page==DISPLAY_HMI_PAGE_NMEA) { UiGnssCycleFilter(&status); }
          else { UiCaptureRequest(PX4LITE_CAPTURE_SELECT,(uint8_t)((status.source+1U)%4U),0U); }
        }
        else { UiCaptureRequest(button->action==UI_ACTION_CAPTURE_CLEAR?PX4LITE_CAPTURE_CLEAR:(status.running?PX4LITE_CAPTURE_PAUSE:PX4LITE_CAPTURE_START),status.source,status.filter); }
        s_content_pending = 1U;
      }
      break;
    case UI_ACTION_CAPTURE_MODE:
      s_inspector_mode=(uint8_t)((s_inspector_mode+1U)%(s_current_lvgl_page==DISPLAY_HMI_PAGE_NMEA?2U:3U));s_inspector_page=0U;s_content_pending = 1U;break;
    case UI_ACTION_CAPTURE_NEXT:
      if(s_inspector_mode==0U) { s_inspector_row=(uint8_t)((s_inspector_row+1U)%PX4LITE_CAPTURE_SUMMARIES); }
      else { s_inspector_page++; } s_content_pending = 1U;break;
    case UI_ACTION_CAPTURE_SELECT:
      {
        App_CaptureStatus_t status; App_CaptureSummary_t row;
        Px4Lite_Result_t copied=PX4LITE_NOT_READY;
        memset(&status,0,sizeof(status));
        if (App_CopyCaptureStatus(&status)!=PX4LITE_OK) {
          s_selected_ready=0U;(void)UiFormat(s_control_feedback,sizeof(s_control_feedback),"Capture unavailable");s_content_pending=1U;break;
        }
        s_selected_ready=0U;
        if (App_CopyCaptureSummaryRow(status.session_id,s_inspector_row,&row)==PX4LITE_OK) {
          if (status.source==PX4LITE_CAPTURE_GNSS) {
            copied=UiGnssCopySelection(status.session_id,row.latest_token);
          } else { copied=App_CopyCapturedFrame(status.session_id,row.latest_token,&s_selected_capture.mav); }
        }
        if(copied==PX4LITE_OK) {
          s_selected_ready=1U;s_selected_session=status.session_id;s_inspector_mode=1U;s_inspector_page=0U;
          (void)UiFormat(s_control_feedback,sizeof(s_control_feedback),"Selected #%lu",(unsigned long)row.latest_token);
        } else { (void)UiFormat(s_control_feedback,sizeof(s_control_feedback),"Frame unavailable"); }
        s_content_pending = 1U;
      }
      break;
#endif
    case UI_ACTION_SERIAL_CLEAR:
      {
        App_SerialMonitor_t serial;
        if (App_CopySerialMonitor(&serial) == PX4LITE_OK) {
          s_serial_base.rx_bytes = serial.rx_byte_count;
          s_serial_base.tx_bytes = serial.tx_complete_byte_count;
          s_serial_base.rx_frames = serial.rx_valid_frame_count;
          s_serial_base.tx_frames = serial.tx_complete_frame_count;
          s_serial_base.tx_failures = serial.tx_failure_count;
          s_serial_base.frame_errors = serial.rx_frame_error_count;
          s_serial_base.uart_errors = serial.rx_uart_error_count;
          s_serial_base.drops = serial.rx_drop_count;
          s_serial_base.rearm = serial.rx_rearm_failure_count;
          s_serial_counts_cleared = 1U;
        }
        s_content_pending = 1U;
      }
      break;
#if BUSINESS_ENABLE_LOCAL_OBSERVATION
    case UI_ACTION_OBSERVE_GROUP: case UI_ACTION_OBSERVE_FIELD: case UI_ACTION_OBSERVE_INTERVAL:
    case UI_ACTION_OBSERVE_RUN: case UI_ACTION_OBSERVE_FREEZE: case UI_ACTION_OBSERVE_REF:
      {
        App_ObservationStatus_t st;App_ObservationRequest_t r;uint8_t i,group;
        (void)App_CopyObservation(&st,s_last_tick_ms);r.field[0]=st.field[0];r.field[1]=st.field[1];r.interval=st.interval;r.operation=APP_OBSERVE_EDIT;
        group=App_ObservationFieldInfo(st.field[0])->group;
        if(button->action==UI_ACTION_OBSERVE_GROUP) {
          uint8_t step;
          /* 空组直接跳过；禁用采样组保留字段编号，但不能进入用户选择或作为默认第二路。 */
          for(step=1U;step<=7U;step++) {
            uint8_t next_group=(uint8_t)((group+step)%7U);
            for(i=0U;i<APP_OBSERVATION_FIELDS;i++) {
              if(App_ObservationFieldInfo(i)->group==next_group) {
                uint8_t second;
                r.field[0]=i;r.field[1]=i;
                for(second=(uint8_t)(i+1U);second<APP_OBSERVATION_FIELDS;second++) {
                  if(App_ObservationFieldInfo(second)->group==next_group) { r.field[1]=second;break; }
                }
                break;
              }
            }
            if(i<APP_OBSERVATION_FIELDS) { break; }
          }
        }
        else if(button->action==UI_ACTION_OBSERVE_FIELD) { uint8_t ch=(uint8_t)button->argument;for(i=1U;i<=APP_OBSERVATION_FIELDS;i++) { uint8_t field=(uint8_t)((st.field[ch]+i)%APP_OBSERVATION_FIELDS);if(App_ObservationFieldInfo(field)->group==group) { r.field[ch]=field;break; } } }
        else if(button->action==UI_ACTION_OBSERVE_INTERVAL) { r.interval=(uint8_t)((r.interval+1U)%3U); }
        else if(button->action==UI_ACTION_OBSERVE_RUN) { r.operation=st.running?APP_OBSERVE_STOP:APP_OBSERVE_START; }
        else if(button->action==UI_ACTION_OBSERVE_REF) { r.operation=APP_OBSERVE_SET_REF; }
        else { r.operation=st.running?(st.frozen?APP_OBSERVE_RESUME:APP_OBSERVE_FREEZE):APP_OBSERVE_RESET; }
        { Px4Lite_Result_t result=App_RequestObservation(&r);(void)UiFormat(s_control_feedback,sizeof(s_control_feedback),"%s",result==PX4LITE_OK?"Request queued":(result==PX4LITE_BUSY?"Busy":"Rejected")); }
        s_content_pending = 1U;s_layout_requested=1U;
      } break;
#endif
    case UI_ACTION_RECORD_RUN: case UI_ACTION_RECORD_INTERVAL:
      { App_RecordingStatus_t st;App_RecordingRequest_t r;Px4Lite_Result_t result;
        (void)App_CopyRecording(&st,s_last_tick_ms);r.reserved=0U;r.interval=st.interval;
        r.operation=button->action==UI_ACTION_RECORD_INTERVAL?2U:(st.state==PX4LITE_RECORD_RECORDING?1U:0U);
        if(r.operation==2U) { r.interval=(uint8_t)((r.interval+1U)%4U); }
        result=App_RequestRecording(&r);(void)UiFormat(s_control_feedback,sizeof(s_control_feedback),"%s",result==PX4LITE_OK?"Request queued":(result==PX4LITE_BUSY?"Busy":"Not ready"));
        s_content_pending = 1U;s_layout_requested=1U;
      }break;
    case UI_ACTION_MOTOR_MODE:
      if (UiMotorInputReady() && s_value_valid[DISPLAY_HMI_VAR_MOTOR_CONTROL_MODE]) {
        UiControlFeedback(Display_RequestMotorControlMode((s_values[DISPLAY_HMI_VAR_MOTOR_CONTROL_MODE] == PX4LITE_CONTROL_MODE_ATTITUDE_ASSIST) ? PX4LITE_CONTROL_MODE_DIRECT : PX4LITE_CONTROL_MODE_ATTITUDE_ASSIST));
      }
      break;
    case UI_ACTION_RAMP:
      if (UiMotorInputReady()) { UiControlFeedback(Display_RequestMotorAutoTakeoff()); }
      break;
    case UI_ACTION_DOWN:
      if (UiMotorInputReady()) { UiControlFeedback(Display_RequestMotorAutoLanding()); }
      break;
    case UI_ACTION_ATTITUDE: UiControlFeedback(Display_RequestAttitudeAction((Px4Lite_AttitudeAction_t)button->argument)); break;
    default: break;
  }
}

/** @brief 独立模块页没有底栏入口，清除高亮并保留用于返回的主页面。 */
static void Display_LvglHighlightNavigation(void)
{
  Display_HmiPage_t highlight = s_primary_page;
  if (s_current_lvgl_page > DISPLAY_HMI_PAGE_ALARM && UiIsPrimaryExperimentPage()) {
    highlight = DISPLAY_HMI_PAGE_LOGO;
  }
  if (s_nav_highlight == highlight) { return; }
  if (s_nav_highlight != DISPLAY_HMI_PAGE_LOGO) {
    lv_obj_set_style_bg_color(s_buttons[s_nav_highlight - DISPLAY_HMI_PAGE_SELF_CHECK].obj,
                              lv_color_hex(0x142A3B), 0);
  }
  if (highlight != DISPLAY_HMI_PAGE_LOGO) {
    lv_obj_set_style_bg_color(s_buttons[highlight - DISPLAY_HMI_PAGE_SELF_CHECK].obj,
                              lv_color_hex(0x186577), 0);
  }
  s_nav_highlight = highlight;
}

/** @brief 启动时预分配唯一对象池及所有样式属性；保持 40 KiB LVGL 堆配置。 */
static void Display_LvglInitWorkspace(void)
{
  uint16_t i;
  if (s_workspace_ready != 0U) { return; }
  lv_disp_set_theme(lv_disp_get_default(), 0);
  lv_style_init(&s_base_style);
  lv_style_set_pad_all(&s_base_style, 0);
  lv_style_set_border_width(&s_base_style, 0);
  lv_style_set_radius(&s_base_style, 0);
  lv_style_set_bg_opa(&s_base_style, LV_OPA_TRANSP);
  lv_style_set_anim_time(&s_base_style, 0);
  lv_style_init(&s_label_style);
  lv_style_set_text_font(&s_label_style, &display_lvgl_font_zh_16);
  lv_style_set_text_color(&s_label_style, lv_color_hex(UI_COLOR_TEXT));
  lv_style_init(&s_button_style);
  lv_style_set_radius(&s_button_style, 5);
  lv_style_set_bg_opa(&s_button_style, LV_OPA_COVER);
  lv_style_set_border_width(&s_button_style, 1);
  lv_style_set_border_color(&s_button_style, lv_color_hex(0x355269));
  lv_style_init(&s_panel_style);
  lv_style_set_bg_color(&s_panel_style, lv_color_hex(0x12202D));
  lv_style_set_bg_opa(&s_panel_style, LV_OPA_COVER);
  lv_style_set_radius(&s_panel_style, 6);
  s_screen = lv_obj_create(0);
  lv_obj_remove_style_all(s_screen);
  lv_obj_add_style(s_screen, &s_base_style, 0);
  lv_obj_set_size(s_screen, 800, 480);
  lv_obj_set_style_bg_color(s_screen, lv_color_hex(0x08111A), 0);
  lv_obj_set_style_bg_opa(s_screen, LV_OPA_COVER, 0);
  lv_obj_clear_flag(s_screen, LV_OBJ_FLAG_SCROLLABLE);
  for (i = 0U; i < 3U; i++) {
    s_panels[i] = lv_obj_create(s_screen);
    lv_obj_remove_style_all(s_panels[i]);
    lv_obj_add_style(s_panels[i], &s_base_style, 0);
    lv_obj_add_style(s_panels[i], &s_panel_style, 0);
    UiInitGeometry(s_panels[i]);
    lv_obj_clear_flag(s_panels[i], LV_OBJ_FLAG_CLICKABLE);
  }
  for (i = 0U; i < UI_LABEL_COUNT; i++) {
    s_labels[i] = lv_label_create(s_screen);
    lv_obj_set_user_data(s_labels[i], (void *)(uintptr_t)(i + 1U));
    lv_obj_remove_style_all(s_labels[i]);
    lv_obj_add_style(s_labels[i], &s_base_style, 0);
    lv_obj_add_style(s_labels[i], &s_label_style, 0);
    UiInitGeometry(s_labels[i]);
    lv_obj_set_style_text_font(s_labels[i], &display_lvgl_font_zh_16, 0);
    lv_obj_set_style_text_color(s_labels[i], lv_color_hex(UI_COLOR_TEXT), 0);
    lv_label_set_long_mode(s_labels[i], LV_LABEL_LONG_CLIP);
    lv_obj_clear_flag(s_labels[i], LV_OBJ_FLAG_CLICKABLE);
    UiText(s_labels[i], "");
  }
  for (i = 0U; i < UI_BUTTON_COUNT; i++) {
    UiButton_t *button = &s_buttons[i];
    button->obj = lv_obj_create(s_screen);
    lv_obj_remove_style_all(button->obj);
    lv_obj_add_style(button->obj, &s_base_style, 0);
    lv_obj_add_style(button->obj, &s_button_style, 0);
    UiInitGeometry(button->obj);
    lv_obj_set_style_bg_color(button->obj, lv_color_hex(0x173749), 0);
    lv_obj_add_flag(button->obj, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(button->obj, UiButtonEvent, LV_EVENT_ALL, button);
    button->label = lv_label_create(button->obj);
    lv_obj_set_user_data(button->label, (void *)(uintptr_t)(UI_LABEL_COUNT + i + 1U));
    lv_obj_remove_style_all(button->label);
    lv_obj_add_style(button->label, &s_label_style, 0);
    lv_label_set_long_mode(button->label, LV_LABEL_LONG_CLIP);
    UiText(button->label, "");
    lv_obj_clear_flag(button->label, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_align(button->label, LV_ALIGN_CENTER, 0, 0);
  }
  for (i = 0U; i < UI_STATUS_COUNT; i++) {
    s_dots[i] = lv_obj_create(s_screen);
    lv_obj_remove_style_all(s_dots[i]);
    lv_obj_add_style(s_dots[i], &s_base_style, 0);
    UiInitGeometry(s_dots[i]);
    lv_obj_set_style_radius(s_dots[i], LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_bg_opa(s_dots[i], LV_OPA_COVER, 0);
    lv_obj_set_style_bg_color(s_dots[i], lv_color_hex(s_modules[i].id == PX4LITE_MODULE_STORAGE ? UI_COLOR_ERROR : UI_COLOR_MUTED), 0);
    lv_obj_clear_flag(s_dots[i], LV_OBJ_FLAG_CLICKABLE);
  }
  for (i = 0U; i < 4U; i++) {
    s_motor_pwm_bars[i] = lv_slider_create(s_screen);
    lv_obj_remove_style_all(s_motor_pwm_bars[i]);
    lv_obj_add_style(s_motor_pwm_bars[i], &s_base_style, LV_PART_MAIN);
    UiInitGeometry(s_motor_pwm_bars[i]);
    lv_slider_set_range(s_motor_pwm_bars[i], 0, 100);
    lv_obj_set_style_bg_color(s_motor_pwm_bars[i], lv_color_hex(0x2B4052), LV_PART_MAIN);
    lv_obj_set_style_bg_opa(s_motor_pwm_bars[i], LV_OPA_COVER, LV_PART_MAIN);
    lv_obj_set_style_bg_color(s_motor_pwm_bars[i], lv_color_hex(UI_COLOR_ACCENT), LV_PART_INDICATOR);
    lv_obj_set_style_bg_opa(s_motor_pwm_bars[i], LV_OPA_COVER, LV_PART_INDICATOR);
    lv_obj_set_style_bg_color(s_motor_pwm_bars[i], lv_color_hex(0xFFFFFF), LV_PART_KNOB);
    lv_obj_set_style_bg_opa(s_motor_pwm_bars[i], LV_OPA_COVER, LV_PART_KNOB);
    lv_obj_set_style_pad_all(s_motor_pwm_bars[i], 8, LV_PART_KNOB);
    lv_obj_set_style_radius(s_motor_pwm_bars[i], 6, LV_PART_KNOB);
    lv_obj_add_event_cb(s_motor_pwm_bars[i], Display_LvglMotorSliderEventCb, LV_EVENT_ALL,
                       (void *)(uintptr_t)(DISPLAY_HMI_VAR_MOTOR_PWM_1 + i));
  }
  s_attitude_obj = lv_obj_create(s_screen);
  lv_obj_remove_style_all(s_attitude_obj);
  lv_obj_add_style(s_attitude_obj, &s_base_style, 0);
  UiInitGeometry(s_attitude_obj);
  lv_obj_clear_flag(s_attitude_obj, LV_OBJ_FLAG_CLICKABLE);
  lv_obj_add_event_cb(s_attitude_obj, Display_LvglHorizonDrawCb, LV_EVENT_DRAW_POST, 0);
  for (i = 0U; i < UI_NAV_COUNT; i++) {
    (void)UiButton(s_main_titles[i], (lv_coord_t)(8 + i * 132), 430, 124, 44,
                   UI_ACTION_PAGE, (uint16_t)(DISPLAY_HMI_PAGE_SELF_CHECK + i), 0x142A3B);
  }
  lv_scr_load(s_screen);
  s_workspace_ready = 1U;
}

/** @brief 解除上页动态控件的绑定，保留底部导航的位置、文字和动作。 */
static void Display_LvglResetWorkspace(void)
{
  uint16_t i;
  memset(s_text_pending, 0xFF, sizeof(s_text_pending));
  s_content_pending = 0U;
  /* 未使用的槽已隐藏。只有上页启用了换行的标签需要重算裁剪模式。 */
  for (i = 0U; i < s_label_used; i++) {
    lv_obj_add_flag(s_labels[i], LV_OBJ_FLAG_HIDDEN);
    if (lv_label_get_long_mode(s_labels[i]) != LV_LABEL_LONG_CLIP) {
      lv_label_set_long_mode(s_labels[i], LV_LABEL_LONG_CLIP);
    }
  }
  for (i = UI_NAV_COUNT; i < s_button_used; i++) {
    s_buttons[i].action = UI_ACTION_NONE;
    lv_obj_add_flag(s_buttons[i].obj, LV_OBJ_FLAG_HIDDEN);
  }
  for (i = 0U; i < UI_STATUS_COUNT; i++) {
    lv_obj_add_flag(s_dots[i], LV_OBJ_FLAG_HIDDEN); s_state_labels[i] = 0;
  }
  for (i = 0U; i < 3U; i++) { lv_obj_add_flag(s_panels[i], LV_OBJ_FLAG_HIDDEN); }
  for (i = 0U; i < 4U; i++) {
    lv_obj_add_flag(s_motor_pwm_bars[i], LV_OBJ_FLAG_HIDDEN);
    s_motor_slider_dragging[i] = 0U; s_motor_touch_valid[i] = 0U;
    s_motor_pulse_labels[i] = 0;
  }
  lv_obj_add_flag(s_attitude_obj, LV_OBJ_FLAG_HIDDEN);
  for (i = 0U; i < DISPLAY_HMI_VAR_COUNT; i++) { s_value_slots[i].label = 0; }
  for (i = 0U; i < UI_TEXT_ROWS; i++) { s_row_labels[i] = 0; }
  s_alarm_header = 0; s_page_info = 0; s_runtime_label = 0; s_freeze_label = 0;
  s_label_used = 0U; s_button_used = UI_NAV_COUNT;
}

/** @brief 绘制公共页头和六个主入口，二级页面始终提供所属主入口返回。 */
static void Display_LvglLayoutChrome(void)
{
  const char *title;
  uint8_t observe_page = (uint8_t)(BUSINESS_ENABLE_LOCAL_OBSERVATION && s_current_lvgl_page == DISPLAY_HMI_PAGE_OBSERVE);
  uint8_t secondary = (s_current_lvgl_page >= DISPLAY_HMI_PAGE_HIDDEN) ? 1U : 0U;
  if (s_current_lvgl_page == DISPLAY_HMI_PAGE_HIDDEN) { title = "Comm"; }
  else if (s_current_lvgl_page == DISPLAY_HMI_PAGE_DIAGNOSTICS) { title = "Diagnostics"; }
  else if (s_current_lvgl_page == DISPLAY_HMI_PAGE_DETAILS) { title = "Details"; }
#if PX4LITE_ENABLE_LOCAL_CAPTURE
  else if (s_current_lvgl_page == DISPLAY_HMI_PAGE_NMEA) { title = "GNSS Frames"; }
#endif
  else if (s_current_lvgl_page == DISPLAY_HMI_PAGE_SERIAL) { title = "Serial"; }
#if BUSINESS_ENABLE_LOCAL_OBSERVATION
  else if (s_current_lvgl_page == DISPLAY_HMI_PAGE_OBSERVE) { title = "Observe"; }
#endif
  else if (s_current_lvgl_page == DISPLAY_HMI_PAGE_RECORD) { title = "Record"; }
#if PX4LITE_ENABLE_LOCAL_CAPTURE
  else if (s_current_lvgl_page == DISPLAY_HMI_PAGE_INSPECTOR) { title = "Inspector"; }
#endif
  else if (s_current_lvgl_page == DISPLAY_HMI_PAGE_BARO) { title = "Barometer"; }
  else if (s_current_lvgl_page == DISPLAY_HMI_PAGE_REMOTE_ID) { title = "Remote ID"; }
  else { title = s_main_titles[s_current_lvgl_page - DISPLAY_HMI_PAGE_SELF_CHECK]; }
  (void)UiLabel(title, 12, 9, 160, &display_lvgl_font_zh_16, UI_COLOR_TEXT);
  UiValue(DISPLAY_HMI_VAR_VIEW_NODE_ID, 180, 8, 110);
  (void)UiLabel("Uptime", 300, 8, 66, &lv_font_montserrat_14, UI_COLOR_MUTED);
  UiValue(DISPLAY_HMI_VAR_FLIGHT_TIME_S, 370, 7, 120);
  s_freeze_label = UiLabel((s_observation_frozen &&
    ((s_current_lvgl_page == DISPLAY_HMI_PAGE_FLIGHT) || (s_current_lvgl_page == DISPLAY_HMI_PAGE_AIRCRAFT) ||
     (s_current_lvgl_page == DISPLAY_HMI_PAGE_DATA))) ? "FROZEN" : "local", 180, 33, 115, &lv_font_montserrat_14, UI_COLOR_ACCENT);
  s_alarm_header = UiLabel("Alarms N/A", 300, 33, 185, &lv_font_montserrat_14, UI_COLOR_WARN);
  (void)UiButton(observe_page?"E-Stop":"\xE5""\x91""\x8A""\xE8""\xAD""\xA6""", 500, 5, 76, 48, observe_page?UI_ACTION_ESTOP:UI_ACTION_PAGE, DISPLAY_HMI_PAGE_ALARM, 0x4B2634);
  if (s_current_lvgl_page != DISPLAY_HMI_PAGE_HIDDEN) {
    (void)UiButton(observe_page ? "Record" : "Comm", 584, 5, 82, 48, UI_ACTION_PAGE,
      observe_page ? DISPLAY_HMI_PAGE_RECORD : DISPLAY_HMI_PAGE_HIDDEN, 0x173749);
  }
#if PX4LITE_ENABLE_LOCAL_CAPTURE
  else { (void)UiButton("Inspect", 584, 5, 82, 48, UI_ACTION_PAGE, DISPLAY_HMI_PAGE_INSPECTOR, 0x173749); }
#endif
  if (UiIsPrimaryExperimentPage() && UiExperimentPageClosed() &&
      (UI_MODULE_OPEN_MASK & (1UL << UiExperimentPageModule())) != 0U) {
    (void)UiButton("\xE6\x89\x93\xE5\xBC\x80", 676, 5, 112, 48, UI_ACTION_MODULE_OPEN,
                   (uint16_t)UiExperimentPageModule(), 0x214C36); /* 打开 */
  } else if ((s_current_lvgl_page == DISPLAY_HMI_PAGE_FLIGHT) || (s_current_lvgl_page == DISPLAY_HMI_PAGE_AIRCRAFT) ||
             (s_current_lvgl_page == DISPLAY_HMI_PAGE_DATA)) {
    (void)UiButton(s_observation_frozen ? "Resume" : "Freeze", 676, 5, 112, 48, UI_ACTION_FREEZE, 0, 0x173749);
  } else if (secondary != 0U) {
    (void)UiButton("\xE8""\xBF""\x94""\xE5""\x9B""\x9E""", 676, 5, 112, 48, UI_ACTION_BACK, 0, 0x173749);
  }
  Display_LvglHighlightNavigation();
}

/** @brief 同页底部复用活动告警快照，完整列表仍由页头的告警按钮打开。 */
static void Display_LvglLayoutSummary(void)
{
  uint8_t i;
  UiPanel(2U, 8, 342, 784, 82);
  (void)UiLabel("Active Alarms", 18, 352, 130, &lv_font_montserrat_14, UI_COLOR_WARN);
  for (i = 0U; i < UI_ALARM_SUMMARY_COUNT; i++) {
    s_row_labels[UI_ALARM_SUMMARY_ROW + i] =
      UiLabel("", 160, (lv_coord_t)(352 + i * 29), 620, &display_lvgl_font_zh_16, UI_COLOR_TEXT);
  }
}

/** @brief 自检网格与活动告警摘要分别表达当前状态及未解除故障。 */
static void Display_LvglLayoutSelfCheck(void)
{
  uint8_t i;
  uint32_t closed = s_module_experiment.disabled_mask & UI_MODULE_OPEN_MASK;
  UiPanel(0U, 8, 62, 490, 272);
  UiPanel(1U, 506, 62, 286, 272);
  (void)UiLabel("Checks: GNSS IMU Baro LoRa SD", 18, 69, 470, &lv_font_montserrat_14, UI_COLOR_MUTED);
  for (i = 0U; i < UI_STATUS_COUNT; i++) {
    lv_coord_t x = (lv_coord_t)(22 + (i % 3U) * 158);
    lv_coord_t y = (lv_coord_t)(103 + (i / 3U) * 47);
    lv_obj_set_pos(s_dots[i], x, y + 3); lv_obj_set_size(s_dots[i], 12, 12);
    (void)UiLabel(s_modules[i].name, x + 18, y, 133, &lv_font_montserrat_14, UI_COLOR_TEXT);
    s_state_labels[i] = UiLabel("", x + 18, y + 19, 133, &lv_font_montserrat_12, UI_COLOR_MUTED);
    s_state_text[i] = NULL;
    UiUpdateSelfCheckIndicator(i);
    lv_obj_clear_flag(s_dots[i], LV_OBJ_FLAG_HIDDEN);
  }
  if ((closed & (1UL << PX4LITE_MODULE_BARO)) != 0U) {
    (void)UiButton("Baro >", 22, 293, 132, 34, UI_ACTION_PAGE, DISPLAY_HMI_PAGE_BARO, 0x173749);
  }
  if ((closed & (1UL << PX4LITE_MODULE_REMOTE_ID)) != 0U) {
    (void)UiButton("Remote ID >", 170, 293, 132, 34, UI_ACTION_PAGE, DISPLAY_HMI_PAGE_REMOTE_ID, 0x173749);
  }
  (void)UiButton("Diagnostics", 320, 293, 160, 34, UI_ACTION_PAGE, DISPLAY_HMI_PAGE_DIAGNOSTICS, 0x173749);
  (void)UiLabel("Active Alarms", 520, 76, 250, &lv_font_montserrat_16, UI_COLOR_WARN);
  for (i = 0U; i < 4U; i++) {
    s_row_labels[i] = UiLabel("", 520, (lv_coord_t)(111 + i * 44), 260, &display_lvgl_font_zh_16, UI_COLOR_TEXT);
    lv_obj_set_height(s_row_labels[i], 40);
    lv_label_set_long_mode(s_row_labels[i], LV_LABEL_LONG_WRAP);
  }
  (void)UiButton("\xE5""\x91""\x8A""\xE8""\xAD""\xA6""", 670, 290, 106, 38, s_current_lvgl_page==DISPLAY_HMI_PAGE_OBSERVE?UI_ACTION_ESTOP:UI_ACTION_PAGE, DISPLAY_HMI_PAGE_ALARM, 0x4B2634);
}

/** @brief 总输入仅显示已启用来源的电压、电流、功率，环境测量保持独立。 */
static void Display_LvglLayoutFlight(void)
{
  UiPanel(0U, 8, 62, 784, 272);
  UiValueRow(UI_SUPPLY_VOLTAGE_ID, "Voltage", 28, 86, 140);
  UiValueRow(UI_SUPPLY_CURRENT_ID, "Current", 28, 142, 140);
  UiValueRow(DISPLAY_HMI_VAR_INPUT_POWER_MW, "Power", 28, 198, 140);
  UiValueRow(DISPLAY_HMI_VAR_TEMPERATURE, "Temp", 414, 86, 140);
  UiValueRow(DISPLAY_HMI_VAR_HUMIDITY, "Humidity", 414, 142, 140);
  UiValueRow(DISPLAY_HMI_VAR_PRESSURE, "Pressure", 414, 198, 140);
  (void)UiButton("Details >", 614, 285, 162, 40, UI_ACTION_PAGE, DISPLAY_HMI_PAGE_DETAILS, 0x173749);
}

/** @brief 姿态页始终保留仪表；无数据由绘制回调灰显，校准状态不随观察冻结。 */
static void Display_LvglLayoutAttitude(void)
{
  uint8_t closed = UiExperimentPageClosed();
  UiPanel(0U, 8, 62, 284, 272);
  UiPanel(1U, 300, 62, 492, 272);
  lv_obj_set_pos(s_attitude_obj, 26, 64); lv_obj_set_size(s_attitude_obj, 258, 258);
  lv_obj_clear_flag(s_attitude_obj, LV_OBJ_FLAG_HIDDEN);
  s_page_info = UiLabel("", 314, 77, 298, &lv_font_montserrat_14, UI_COLOR_ACCENT);
  UiMainReading(DISPLAY_HMI_VAR_ROLL, "Roll", 314, 113, 145);
  UiMainReading(DISPLAY_HMI_VAR_PITCH, "Pitch", 470, 113, 145);
  UiMainReading(DISPLAY_HMI_VAR_YAW, "Relative yaw", 630, 113, 145);
  s_row_labels[0] = UiLabel(closed ? "Accel mg   X N/A   Y N/A   Z N/A" : "Accel mg   N/A",
                           314, 171, 462, &lv_font_montserrat_14, UI_COLOR_TEXT);
  s_row_labels[1] = UiLabel(closed ? "Gyro mdps   X N/A   Y N/A   Z N/A" : "Gyro mdps   N/A",
                           314, 196, 462, &lv_font_montserrat_14, UI_COLOR_TEXT);
  s_row_labels[2] = UiLabel(closed ? "Sample age N/A   Interval N/A" : "Sample age N/A",
                           314, 221, 462, &lv_font_montserrat_14, UI_COLOR_MUTED);
  if (closed) {
    (void)UiLabel("Calibration N/A", 314, 247, 460, &display_lvgl_font_zh_16, UI_COLOR_TEXT);
  } else {
    UiValue(DISPLAY_HMI_VAR_ATTITUDE_PHASE, 314, 247, 460);
    (void)UiButton("IMU >", 672, 68, 104, 40, UI_ACTION_PAGE, DISPLAY_HMI_PAGE_DETAILS, 0x173749);
    (void)UiButton("BIAS", 310, 275, 145, 48, UI_ACTION_ATTITUDE, PX4LITE_ATTITUDE_ACTION_BIAS, 0x173749);
    (void)UiButton("ZERO", 470, 275, 145, 48, UI_ACTION_ATTITUDE, PX4LITE_ATTITUDE_ACTION_ZERO, 0x173749);
    (void)UiButton("RESTORE", 630, 275, 145, 48, UI_ACTION_ATTITUDE, PX4LITE_ATTITUDE_ACTION_RESTORE, 0x173749);
  }
}

/** @brief 正常GNSS页面保留定位字段、物理单位和原有测量/捕获入口。 */
static void Display_LvglLayoutGnss(void)
{
  uint8_t closed = UiExperimentPageClosed();
  UiPanel(0U, 8, 62, 474, 272);
  UiPanel(1U, 490, 62, 302, 272);
  s_page_info = UiLabel("", 26, 78, 432, &lv_font_montserrat_14, UI_COLOR_ACCENT);
  UiMainReading(DISPLAY_HMI_VAR_LATITUDE, "Latitude (deg)", 26, 115, 207);
  UiMainReading(DISPLAY_HMI_VAR_LONGITUDE, "Longitude (deg)", 245, 115, 215);
  UiValueRow(DISPLAY_HMI_VAR_ALTITUDE, "Altitude", 26, 183, 134);
  UiValueRow(DISPLAY_HMI_VAR_GNSS_SPEED, "Ground speed", 26, 219, 134);
  s_row_labels[1] = UiLabel("Course N/A", 26, 255, 430, &lv_font_montserrat_14, UI_COLOR_TEXT);
  s_row_labels[0] = UiLabel("Position age N/A", 26, 289, 230, &lv_font_montserrat_14, UI_COLOR_MUTED);
  UiMainReading(DISPLAY_HMI_VAR_GNSS_FIX, "Fix", 508, 78, 265);
  UiValueRow(DISPLAY_HMI_VAR_GNSS_SAT_COUNT, "Sats used", 508, 147, 88);
  UiValueRow(DISPLAY_HMI_VAR_GNSS_HDOP, "HDOP", 508, 184, 88);
  UiValueRow(DISPLAY_HMI_VAR_GNSS_TIME, "UTC", 508, 221, 88);
#if PX4LITE_ENABLE_LOCAL_CAPTURE
  if (!closed) { (void)UiButton("Frames >", 497, 278, 126, 44, UI_ACTION_PAGE, DISPLAY_HMI_PAGE_NMEA, 0x173749); }
#endif
  if (!closed) { (void)UiButton("Details >", 633, 278, 145, 44, UI_ACTION_PAGE, DISPLAY_HMI_PAGE_DETAILS, 0x173749); }
}

/** @brief 固定池容纳四个动作按钮；锁状态来自本机App，解锁不会隐式提交油门。 */
static void Display_LvglLayoutMotor(void)
{
  uint8_t i;
  UiButton_t *mode;
  static const char * const names[4] = {"Motor 1", "Motor 2", "Motor 3", "Motor 4"};
  UiPanel(0U, 8, 62, 784, 272);
  mode = UiButton("", 548, 76, 108, 42, UI_ACTION_MOTOR_MODE, 0, 0x173749);
  (void)UiButton("Details >", 666, 76, 110, 42, UI_ACTION_PAGE, DISPLAY_HMI_PAGE_DETAILS, 0x173749);
  s_value_slots[DISPLAY_HMI_VAR_MOTOR_CONTROL_MODE].label = mode->label;
  Display_LvglFormatValue(DISPLAY_HMI_VAR_MOTOR_CONTROL_MODE, s_values[DISPLAY_HMI_VAR_MOTOR_CONTROL_MODE],
                          s_value_slots[DISPLAY_HMI_VAR_MOTOR_CONTROL_MODE].text);
  UiText(mode->label, s_value_slots[DISPLAY_HMI_VAR_MOTOR_CONTROL_MODE].text);
  UiValue(DISPLAY_HMI_VAR_MOTOR_OPERATION_STATE, 548, 120, 228);
  UiValue(DISPLAY_HMI_VAR_MOTOR_LOCKED, 548, 144, 228);
  for (i = 0U; i < 4U; i++) {
    lv_coord_t x = (lv_coord_t)(46 + i * 126);
    Display_HmiVariableId_t target = (Display_HmiVariableId_t)(DISPLAY_HMI_VAR_MOTOR_TARGET_1 + i);
    (void)UiLabel(names[i], x - 12, 75, 112, &display_lvgl_font_zh_16, UI_COLOR_TEXT);
    lv_slider_set_range(s_motor_pwm_bars[i],0,100);
    lv_obj_set_pos(s_motor_pwm_bars[i], x + 14, 108); lv_obj_set_size(s_motor_pwm_bars[i], 30, 128);
    if (s_value_valid[target]) {
      s_control_update_active = 1U;
      lv_slider_set_value(s_motor_pwm_bars[i], Display_LvglClampPercent(s_values[target]), LV_ANIM_OFF);
      s_control_update_active = 0U;
      lv_obj_clear_flag(s_motor_pwm_bars[i], LV_OBJ_FLAG_HIDDEN);
    }
    UiValue(target, x - 12, 252, 112);
    UiValue((Display_HmiVariableId_t)(DISPLAY_HMI_VAR_MOTOR_PWM_1 + i), x - 12, 278, 112);
    s_motor_pulse_labels[i] = UiLabel(s_motor_pulse_valid[i] ? s_motor_pulse_text[i] : "N/A", x - 12, 304, 112, &lv_font_montserrat_14, UI_COLOR_MUTED);
  }
  (void)UiButton("Ramp up", 548, 166, 228, 32, UI_ACTION_RAMP, 0, 0x173749);
  (void)UiButton("E-Stop", 548, 204, 228, 40, UI_ACTION_ESTOP, 0, 0x782538);
  (void)UiButton("Ramp down", 548, 250, 228, 32, UI_ACTION_DOWN, 0, 0x214C36);
  (void)UiButton("Lock N/A", 548, 288, 228, 36, UI_ACTION_MOTOR_LOCK, 0, 0x173749);
  UiMotorLockControls();
}

/** @brief 二级数据详情共用标签池；逐路步进保留0..100%和Control保护。 */
static void Display_LvglLayoutDetails(void)
{
  uint8_t i;
  UiPanel(0U, 8, 62, 784, 272);
  s_page_info = UiLabel("", 24, 73, 472, &lv_font_montserrat_14, UI_COLOR_ACCENT);
  (void)UiButton("Next data", 648, 67, 132, 38, UI_ACTION_DETAILS_NEXT, 0, 0x173749);
  if (s_details_kind != UI_DETAILS_MOTOR) {
    (void)UiButton("Serial >",504,67,132,38,UI_ACTION_PAGE,DISPLAY_HMI_PAGE_SERIAL,0x173749);
#if BUSINESS_ENABLE_LOCAL_OBSERVATION
    (void)UiButton("Observe >",504,293,132,33,UI_ACTION_PAGE,DISPLAY_HMI_PAGE_OBSERVE,0x173749);
#endif
    (void)UiButton("Record >",648,293,132,33,UI_ACTION_PAGE,DISPLAY_HMI_PAGE_RECORD,0x173749);
  }
  for (i = 0U; i < 6U; i++) { s_row_labels[i] = UiLabel("", 26, (lv_coord_t)(113 + i * 31), 748, &lv_font_montserrat_14, UI_COLOR_TEXT); }
  if (s_details_kind == UI_DETAILS_MOTOR) {
    (void)UiButton("Next motor", 24, 293, 150, 33, UI_ACTION_MOTOR_CHANNEL, 0, 0x173749);
    (void)UiButton("-1%", 190, 293, 110, 33, UI_ACTION_MOTOR_STEP, 0, 0x173749);
    (void)UiButton("+1%", 316, 293, 110, 33, UI_ACTION_MOTOR_STEP, 1, 0x173749);
    (void)UiButton("E-Stop", 638, 293, 140, 33, UI_ACTION_ESTOP, 0, 0x782538);
    UiMotorLockControls();
  }
  Display_LvglUpdateDetails();
}

/** @brief App已授权新鲜的字段允许复制时抢占；显示年龄以0为下限，不把未来1ms展开成整圈。 */
static uint32_t Display_LvglGnssFieldAge(uint32_t now_ms, uint32_t source_ms)
{
  uint32_t age = now_ms - source_ms;
  return age <= APP_NAVIGATION_MAX_AGE_MS ? age : 0U;
}

/** @brief 显示定位质量和新鲜度，数值由应用层导航快照提供。 */
static void Display_LvglFormatGnssDetails(uint32_t now_ms)
{
  App_GnssDetails_t gnss;
  Px4Lite_Result_t result;
  result = App_CopyGnssDetails(&gnss, now_ms);
  (void)UiFormat(s_page_info_text, sizeof(s_page_info_text), "%s", "GNSS / Nav");
  UiText(s_page_info, s_page_info_text);
  if (result == PX4LITE_NOT_READY) { return; }
  if (result == PX4LITE_OK && (gnss.valid_mask & PX4LITE_GNSS_VALID_NAV_STATUS)) {
    (void)UiFormat(s_row_text[0], UI_ROW_TEXT_LEN, "%s / used satellites %u / age %lums", Display_LvglGnssFixText(Px4Lite_GnssFixLevel(&gnss, now_ms, PX4LITE_GNSS_MAX_AGE_MS)),
      (unsigned int)gnss.satellites_used, (unsigned long)Display_LvglGnssFieldAge(now_ms, gnss.status_update_ms));
  } else { (void)UiFormat(s_row_text[0], UI_ROW_TEXT_LEN, "%s", "Fix N/A / used satellites N/A"); }
  if ((gnss.valid_mask & PX4LITE_GNSS_VALID_POSITION) && gnss.hdop_x100 != 0U) {
    (void)UiFormat(s_row_text[1], UI_ROW_TEXT_LEN, "Position valid / age %lums / HDOP %.2f", (unsigned long)Display_LvglGnssFieldAge(now_ms, gnss.position_update_ms), (double)gnss.hdop_x100/100.0);
  } else {
    (void)UiFormat(s_row_text[1], UI_ROW_TEXT_LEN, "%s", gnss.valid_mask & PX4LITE_GNSS_VALID_POSITION ? "Position valid / HDOP N/A" : "Position N/A / HDOP N/A");
  }
  if (gnss.valid_mask & PX4LITE_GNSS_VALID_VELOCITY) { (void)UiFormat(s_row_text[2], UI_ROW_TEXT_LEN, "Ground speed %.2fm/s / course %.2fdeg / age %lums", (double)gnss.ground_speed_cms/100.0, (double)gnss.heading_deg100/100.0, (unsigned long)Display_LvglGnssFieldAge(now_ms, gnss.velocity_update_ms)); }
  if (gnss.valid_mask & PX4LITE_GNSS_VALID_ALTITUDE) {
    (void)UiFormat(s_row_text[3], UI_ROW_TEXT_LEN, "Altitude valid / age %lums", (unsigned long)Display_LvglGnssFieldAge(now_ms, gnss.altitude_update_ms));
  } else { (void)UiFormat(s_row_text[3], UI_ROW_TEXT_LEN, "%s", "Altitude N/A"); }
  if ((gnss.valid_mask & PX4LITE_GNSS_VALID_TIME) && gnss.utc_sec < 86400U) {
    (void)UiFormat(s_row_text[4], UI_ROW_TEXT_LEN, "UTC %02lu:%02lu:%02lu / age %lums", (unsigned long)(gnss.utc_sec / 3600U),
      (unsigned long)((gnss.utc_sec / 60U) % 60U), (unsigned long)(gnss.utc_sec % 60U), (unsigned long)Display_LvglGnssFieldAge(now_ms, gnss.time_update_ms));
  } else { (void)UiFormat(s_row_text[4], UI_ROW_TEXT_LEN, "%s", "UTC N/A"); }
}

/**
 * @brief 仅格式化本机Power Details的V/A/W三行；不修改源快照、原始观察或实验数据。
 * @param[in] env App已复制的环境快照，只读；调用方保证非NULL。
 * @param[in] now_ms 本轮真实显示时间，单位ms，仅用于原有测量年龄文字。
 * @details 先按有效电压的原始mV判显示门槛；仅有效低压触发整组N/A。
 *          缺电压时保留原有独立电流显示；缺电流时只显示电压，真实0A仍显示0A/0W。
 *          不用格式化后的舍入值判断，不改变上层快照各字段的有效位。
 */
static void Display_LvglFormatSupplyDetails(const App_EnvironmentSnapshot_t *env, uint32_t now_ms)
{
  uint32_t voltage_mv, voltage_bit, current_bit, measurement_ms;
  int32_t current_ma;
  uint8_t voltage_valid, hidden_for_low_voltage, voltage_visible, current_visible;
#if PX4LITE_ENABLE_BATTERY2
  voltage_mv = env->voltage2_mv; current_ma = env->current2_ma;
  voltage_bit = APP_ENV_VALID_VOLTAGE2; current_bit = APP_ENV_VALID_CURRENT2;
  measurement_ms = env->power2_measurement_ms;
#else
  voltage_mv = env->voltage_mv; current_ma = env->current_ma;
  voltage_bit = APP_ENV_VALID_VOLTAGE1; current_bit = APP_ENV_VALID_CURRENT1;
  measurement_ms = env->power1_measurement_ms;
#endif
  voltage_valid = (uint8_t)((env->valid_mask & voltage_bit) != 0U);
  hidden_for_low_voltage = (uint8_t)(voltage_valid && !Display_SupplyVoltageVisible(voltage_mv));
  voltage_visible = (uint8_t)(voltage_valid && !hidden_for_low_voltage);
  current_visible = (uint8_t)(((env->valid_mask & current_bit) != 0U) && !hidden_for_low_voltage);
  if (voltage_visible) { (void)UiFormat(s_row_text[2], UI_ROW_TEXT_LEN, "Voltage %.3fV / age %lums", (double)voltage_mv/1000.0, (unsigned long)(now_ms-measurement_ms)); }
  else { (void)UiFormat(s_row_text[2], UI_ROW_TEXT_LEN, "%s", "Voltage N/A"); }
  if (current_visible) { (void)UiFormat(s_row_text[3], UI_ROW_TEXT_LEN, "Current %.3fA", (double)current_ma/1000.0); }
  else { (void)UiFormat(s_row_text[3], UI_ROW_TEXT_LEN, "%s", "Current N/A"); }
  if (voltage_visible && current_visible) { (void)UiFormat(s_row_text[4], UI_ROW_TEXT_LEN, "Power %.3fW", (double)voltage_mv*(double)current_ma/1000000.0); }
  else { (void)UiFormat(s_row_text[4], UI_ROW_TEXT_LEN, "%s", "Power N/A"); }
}

/** @brief 各详情域独立展示测量；本机电源三行应用显示门槛，其余域保持逐字段有效性。 */
static void Display_LvglUpdateDetails(void)
{
  uint8_t i;
  uint32_t now = s_last_tick_ms;
  union { App_ImuSnapshot_t imu; App_GnssDetails_t gnss; App_EnvironmentSnapshot_t env; App_MotorSnapshot_t motor; } data;
  static const char * const names[4] = {"IMU / raw body axes", "GNSS / measurement domains", "Power / Environment", "Motor / commanded PWM"};
  s_content_pending = 0U;
  s_details_due_ms = s_last_tick_ms + 200U;
  (void)UiFormat(s_page_info_text, sizeof(s_page_info_text), "%s", names[s_details_kind]); UiText(s_page_info, s_page_info_text);
  s_row_written = 0U;
  if (s_details_kind == UI_DETAILS_IMU) {
    Px4Lite_Result_t result = App_CopyImuLatest(&data.imu, now);
    if (result == PX4LITE_NOT_READY) { (void)UiFormat(s_row_text[0], UI_ROW_TEXT_LEN, "IMU waiting for sample"); }
    else { (void)UiFormat(s_row_text[0], UI_ROW_TEXT_LEN, "Sample #%lu / age %lums / %s", (unsigned long)data.imu.header.sequence,
      (unsigned long)(now - data.imu.header.sample_time_ms), result == PX4LITE_OK ? "valid" : "STALE"); }
    if (result == PX4LITE_OK) {
      (void)UiFormat(s_row_text[1], UI_ROW_TEXT_LEN, "Accel mg: X %ld / Y %ld / Z %ld", (long)data.imu.accel_mg[0], (long)data.imu.accel_mg[1], (long)data.imu.accel_mg[2]);
      (void)UiFormat(s_row_text[2], UI_ROW_TEXT_LEN, "Gyro mdps: X %ld / Y %ld / Z %ld", (long)data.imu.gyro_mdps[0], (long)data.imu.gyro_mdps[1], (long)data.imu.gyro_mdps[2]);
      (void)UiFormat(s_row_text[3], UI_ROW_TEXT_LEN, "IMU temperature %.2f C / interval %uus", (double)data.imu.temperature_cdeg / 100.0, (unsigned int)data.imu.sample_period_us);
    }
    { App_AttitudeStatus_t status; (void)App_CopyAttitudeStatus(&status);
      (void)UiFormat(s_row_text[4], UI_ROW_TEXT_LEN, "Action %u / phase %u / progress %u%% / reason %u", (unsigned int)status.action, (unsigned int)status.phase, (unsigned int)status.progress, (unsigned int)status.reason);
      (void)UiFormat(s_row_text[5], UI_ROW_TEXT_LEN, "Bias %s / display reference %s / %s", status.bias_valid ? "set" : "none", status.reference_active ? "set" : "none", s_control_feedback); }
  } else if (s_details_kind == UI_DETAILS_GNSS) {
    Display_LvglFormatGnssDetails(now);
  } else if (s_details_kind == UI_DETAILS_POWER) {
    (void)App_CopyEnvironment(&data.env, now);
    if ((data.env.valid_mask & APP_ENV_VALID_PRESSURE_TEMPERATURE) != 0U) { (void)UiFormat(s_row_text[0], UI_ROW_TEXT_LEN, "Pressure %.1fPa / temperature %.2fC / age %lums", (double)data.env.pressure_pa, (double)data.env.temperature_c, (unsigned long)(now-data.env.environment_measurement_ms)); }
    if ((data.env.valid_mask & APP_ENV_VALID_HUMIDITY) != 0U) { (void)UiFormat(s_row_text[1], UI_ROW_TEXT_LEN, "Humidity %.1f%%", (double)data.env.relative_humidity_pct); }
    Display_LvglFormatSupplyDetails(&data.env, now);
    (void)UiFormat(s_row_text[5], UI_ROW_TEXT_LEN, "Input supply");
  } else {
    if (App_CopyMotor(&data.motor, now) == PX4LITE_OK) {
      (void)UiFormat(s_row_text[0], UI_ROW_TEXT_LEN, "Selected motor %u / %s / state %u", (unsigned int)s_motor_selected+1U, data.motor.control_mode ? "Assist" : "Direct", (unsigned int)data.motor.operation_state);
      for (i = 0U; i < 4U; i++) { (void)UiFormat(s_row_text[1U+i], UI_ROW_TEXT_LEN, "Motor %u / Target %u%% / Output %u%% / PWM %uus", (unsigned int)i+1U, (unsigned int)data.motor.base_percent[i], (unsigned int)data.motor.duty_percent[i], (unsigned int)data.motor.pulse_us[i]); }
      (void)UiFormat(s_row_text[5], UI_ROW_TEXT_LEN, "Command age %lums / %s", (unsigned long)(now-data.motor.header.sample_time_ms), s_control_feedback);
    }
  }
  UiRowsFinish(6U, "N/A");
}

/** @brief 活动告警分页，全部 16 项可读；无数据与无活动告警独立表达。 */
static void Display_LvglLayoutAlarms(void)
{
  uint8_t i;
  UiPanel(0U, 8, 62, 784, 272);
  (void)UiLabel("Active Alarms", 24, 74, 208, &lv_font_montserrat_16, UI_COLOR_WARN);
  s_page_info = UiLabel("", 258, 74, 210, &lv_font_montserrat_14, UI_COLOR_MUTED);
  (void)UiButton("Next", 674, 68, 102, 38, UI_ACTION_ALARM_NEXT, 0, 0x173749);
  for (i = 0U; i < 5U; i++) {
    s_row_labels[i] = UiLabel("", 26, (lv_coord_t)(117 + i * 42), 748, &display_lvgl_font_zh_16, UI_COLOR_TEXT);
    lv_obj_set_height(s_row_labels[i], 40);
    lv_label_set_long_mode(s_row_labels[i], LV_LABEL_LONG_WRAP);
  }
}

/** @brief 模块状态、故障与运行诊断共用二级页面。 */
static void Display_LvglLayoutDiagnostics(void)
{
  uint8_t i;
  UiPanel(0U, 8, 62, 784, 362);
  s_runtime_label = UiLabel("", 24, 75, 630, &lv_font_montserrat_14, UI_COLOR_MUTED);
  (void)UiButton("Next", 680, 68, 98, 40, UI_ACTION_DIAG_NEXT, 0, 0x173749);
  s_page_info = UiLabel("", 24, 106, 744, &lv_font_montserrat_14, UI_COLOR_ACCENT);
  for (i = 0U; i < 6U; i++) {
    s_row_labels[i] = UiLabel("", 24, (lv_coord_t)(142 + i * 43), 752, &lv_font_montserrat_14, UI_COLOR_TEXT);
    lv_obj_set_height(s_row_labels[i], 40); lv_label_set_long_mode(s_row_labels[i], LV_LABEL_LONG_WRAP);
  }
}

/** @brief 关闭时覆盖已有详情页，提供返回主页面或重新开启模块的入口。 */
static void Display_LvglLayoutClosedModule(void)
{
  Px4Lite_ModuleId_t module = UiExperimentPageModule();
  UiPanel(0U, 8, 62, 784, 272);
  (void)UiLabel("\xE5" "\xB7" "\xB2" "\xE5" "\x85" "\xB3" "\xE9" "\x97" "\xAD",
                28, 86, 200, &display_lvgl_font_zh_16, UI_COLOR_MUTED); /* 已关闭 */
  if ((UI_MODULE_OPEN_MASK & (1UL << module)) != 0U) {
    (void)UiButton("\xE6\x89\x93\xE5\xBC\x80", 28, 128, 146, 44,
                   UI_ACTION_MODULE_OPEN, (uint16_t)module, 0x214C36); /* 打开 */
  }
}

/** @brief 气压页显示环境实测；Remote ID 页显示本机 UART4 提交和广播身份。 */
static void Display_LvglLayoutExperimentModule(Px4Lite_ModuleId_t module)
{
  uint8_t closed = UiExperimentPageClosed();
  UiPanel(0U, 8, 62, 784, 272);
  s_page_info = UiLabel("", 28, 79, 744, &lv_font_montserrat_14, UI_COLOR_ACCENT);
  if (module == PX4LITE_MODULE_BARO) {
    UiMainReading(DISPLAY_HMI_VAR_PRESSURE, "Pressure", 28, 124, 242);
    UiMainReading(DISPLAY_HMI_VAR_TEMPERATURE, "Temperature", 302, 124, 190);
    UiMainReading(DISPLAY_HMI_VAR_HUMIDITY, "Relative humidity", 537, 124, 228);
    s_row_labels[0] = UiLabel("Sample age N/A", 28, 213, 744, &lv_font_montserrat_16, UI_COLOR_TEXT);
    s_row_labels[1] = UiLabel("Read errors N/A   Recoveries N/A", 28, 258, 744, &lv_font_montserrat_14, UI_COLOR_MUTED);
  } else {
    (void)UiLabel("UART4 submitted frames", 28, 116, 345, &lv_font_montserrat_14, UI_COLOR_MUTED);
    s_row_labels[0] = UiLabel("N/A", 28, 140, 345, &lv_font_montserrat_24, UI_COLOR_TEXT);
    if (s_row_labels[0]) { lv_obj_set_height(s_row_labels[0], 32); }
    s_row_labels[2] = UiLabel("Last submit N/A", 28, 187, 345, &lv_font_montserrat_16, UI_COLOR_TEXT);
    s_row_labels[1] = UiLabel("TX errors: N/A   DMA busy: N/A", 397, 139, 370, &lv_font_montserrat_16, UI_COLOR_TEXT);
    (void)UiLabel("Product ID", 397, 186, 370, &lv_font_montserrat_14, UI_COLOR_MUTED);
    if (!closed) { App_FormatLocalProductId(s_local_product_id, sizeof(s_local_product_id)); }
    s_row_labels[3] = UiLabel(closed ? "N/A" : s_local_product_id, 397, 211, 370, &lv_font_montserrat_16, UI_COLOR_TEXT);
    (void)UiLabel("UART4 submission to ESP32. Check RF reception on a receiver.",
                  28, 278, 744, &lv_font_montserrat_14, UI_COLOR_MUTED);
  }
}

/** @brief 本机链路、教学发送与节点配置共用既有布局池。 */
static void Display_LvglLayoutComm(void)
{
  static const char * const next_view[UI_COMM_VIEW_COUNT]={"Config >","Local >","Experiment >"};
  uint8_t closed = UiExperimentPageClosed();
  UiPanel(0U,8,62,784,272);
  s_page_info=UiLabel("",24,71,480,&lv_font_montserrat_14,UI_COLOR_ACCENT);
  if (!closed) { (void)UiButton(next_view[s_comm_view],634,65,146,42,UI_ACTION_COMM_VIEW,0,0x173749); }
  if (closed || s_comm_view == UI_COMM_LOCAL) {
    UiMainReading(DISPLAY_HMI_VAR_LORA_TX_COUNT, "Local TX completed", 28, 121, 244);
    UiMainReading(DISPLAY_HMI_VAR_LORA_RX_COUNT, "RX frames", 298, 121, 209);
    UiMainReading(DISPLAY_HMI_VAR_LORA_LOSS_RATE, "Loss estimate", 537, 121, 227);
    s_row_labels[0] = UiLabel("RX node N/A / Frames N/A", 28, 202, 744, &lv_font_montserrat_16, UI_COLOR_TEXT);
    s_row_labels[1] = UiLabel("Peer heartbeat N/A   Peer loss est. N/A", 28, 238, 744, &lv_font_montserrat_14, UI_COLOR_MUTED);
    s_row_labels[2] = UiLabel("Lab TX N/A   RX CRC errors N/A   RX drops N/A", 28, 276, 744, &lv_font_montserrat_14, UI_COLOR_MUTED);
    return;
  }
  if(!s_comm_draft_ready) { s_comm_node=App_GetLocalNodeId(); App_FormatLocalProductId(s_local_product_id,sizeof(s_local_product_id)); s_comm_draft_ready=1U; }
  if(s_comm_view==UI_COMM_EXPERIMENT) {
    (void)UiFormat(s_row_text[0],UI_ROW_TEXT_LEN,"Data: %s",s_comm_data_names[s_comm_data]);
    (void)UiButton(s_row_text[0],26,112,242,48,UI_ACTION_LAB_DATA,0,0x173749);
    (void)UiFormat(s_row_text[1],UI_ROW_TEXT_LEN,"Interval: %lus",(unsigned long)(s_comm_intervals[s_comm_interval_index]/1000U));
    (void)UiButton(s_row_text[1],286,112,234,48,UI_ACTION_LAB_INTERVAL,0,0x173749);
    s_row_labels[2]=UiLabel("",28,176,744,&lv_font_montserrat_14,UI_COLOR_TEXT);
    s_row_labels[3]=UiLabel("",28,205,744,&lv_font_montserrat_14,UI_COLOR_TEXT);
    (void)UiButton("Send",26,258,224,52,UI_ACTION_LAB_COMMAND,PX4LITE_LAB_SEND,0x173749);
    (void)UiButton("Start",280,258,224,52,UI_ACTION_LAB_COMMAND,PX4LITE_LAB_START,0x214C36);
    (void)UiButton("Stop",534,258,244,52,UI_ACTION_LAB_COMMAND,PX4LITE_LAB_STOP,0x782538);
  } else {
    s_row_labels[0]=UiLabel("",28,116,744,&lv_font_montserrat_14,UI_COLOR_TEXT);
    s_row_labels[1]=UiLabel("",28,147,344,&lv_font_montserrat_14,UI_COLOR_TEXT);
    s_control_update_active=1U; lv_slider_set_range(s_motor_pwm_bars[0],1,250);
    lv_slider_set_value(s_motor_pwm_bars[0],s_comm_node,LV_ANIM_OFF); s_control_update_active=0U;
    lv_obj_set_pos(s_motor_pwm_bars[0],42,194); lv_obj_set_size(s_motor_pwm_bars[0],324,24);
    lv_obj_clear_state(s_motor_pwm_bars[0], LV_STATE_DISABLED);
    lv_obj_clear_flag(s_motor_pwm_bars[0],LV_OBJ_FLAG_HIDDEN);
    (void)UiFormat(s_row_text[2],UI_ROW_TEXT_LEN,"Channel: %u",(unsigned int)s_comm_channels[s_comm_channel_index]);
    (void)UiButton(s_row_text[2],416,112,350,40,UI_ACTION_CHANNEL,0,0x173749);
    s_row_labels[3]=UiLabel("",416,160,354,&lv_font_montserrat_14,UI_COLOR_TEXT);
    s_row_labels[4]=UiLabel("",416,181,354,&lv_font_montserrat_14,UI_COLOR_TEXT);
    s_row_labels[5]=UiLabel("",416,202,354,&lv_font_montserrat_14,UI_COLOR_TEXT);
    s_row_labels[6]=UiLabel("",416,223,354,&lv_font_montserrat_14,UI_COLOR_TEXT);
    (void)UiLabel(s_local_product_id,28,234,374,&lv_font_montserrat_12,UI_COLOR_MUTED);
    (void)UiButton("Save Node",26,263,224,48,UI_ACTION_LAB_COMMAND,PX4LITE_LAB_SAVE_NODE,0x173749);
    (void)UiButton("Apply CH",280,263,224,48,UI_ACTION_LAB_COMMAND,PX4LITE_LAB_APPLY_CHANNEL,0x173749);
    (void)UiButton("Restore",534,263,244,48,UI_ACTION_LAB_COMMAND,PX4LITE_LAB_RESTORE,0x173749);
  }
}

/** @brief 手动记录页，复用固定控件池。 */
static void Display_LvglLayoutRecording(void)
{
  uint8_t i;App_RecordingStatus_t st;(void)App_CopyRecording(&st,s_last_tick_ms);UiPanel(0U,8,62,784,272);
  (void)UiButton(st.state==PX4LITE_RECORD_RECORDING?"Stop":"Start",24,70,130,36,UI_ACTION_RECORD_RUN,0,0x214C36);
  (void)UiButton("Interval >",170,70,140,36,UI_ACTION_RECORD_INTERVAL,0,0x173749);
#if BUSINESS_ENABLE_LOCAL_OBSERVATION
  (void)UiButton("Observe >",638,70,140,36,UI_ACTION_PAGE,DISPLAY_HMI_PAGE_OBSERVE,0x173749);
#endif
  for(i=0U;i<8U;i++) { s_row_labels[i]=UiLabel("",24,(lv_coord_t)(115+i*26),748,&lv_font_montserrat_14,UI_COLOR_TEXT); }
  Display_LvglUpdateRecording();
}
/** @brief 排队、写入、同步均为本会话记录条数；SD首因单独显示。 */
static void Display_LvglUpdateRecording(void)
{
  App_RecordingStatus_t st;uint8_t i;static const char * const states[6]={"Stopped","Recording","Stopping / wait sync","Saved","Partial","Error"};
  s_content_pending = 0U;
  s_secondary_due_ms = s_last_tick_ms + 200U;
  static const uint16_t intervals[4]={1000U,2000U,5000U,10000U};(void)App_CopyRecording(&st,s_last_tick_ms);
  /* 请求由storage异步完成，按钮也必须跟随已发布状态。 */
  for(i=0U;i<s_button_used;i++) {
    if(s_buttons[i].action==UI_ACTION_RECORD_RUN) {
      UiText(s_buttons[i].label,st.state==PX4LITE_RECORD_RECORDING?"Stop":(st.state==PX4LITE_RECORD_STOPPING?"Wait":"Start"));
      if(st.pending || st.state==PX4LITE_RECORD_STOPPING) { lv_obj_add_state(s_buttons[i].obj,LV_STATE_DISABLED); }
      else { lv_obj_clear_state(s_buttons[i].obj,LV_STATE_DISABLED); }
    }
  }
  (void)UiFormat(s_row_text[0],UI_ROW_TEXT_LEN,"%s / session %lu / %u ms",states[st.state<6U?st.state:5U],(unsigned long)st.session_id,(unsigned int)intervals[st.interval]);
  (void)UiFormat(s_row_text[1],UI_ROW_TEXT_LEN,"Action #%lu / done #%lu / %s / result %d",(unsigned long)st.request_id,(unsigned long)st.completed_request_id,st.pending?"Request queued":"Handled",(int)st.result);
  (void)UiFormat(s_row_text[2],UI_ROW_TEXT_LEN,"Accepted %lu / Queued %lu / outstanding %lu",(unsigned long)st.accepted_count,(unsigned long)st.queued_count,(unsigned long)st.outstanding);
  (void)UiFormat(s_row_text[3],UI_ROW_TEXT_LEN,"Written %lu / Synced %lu",(unsigned long)st.written_count,(unsigned long)st.synced_count);
  (void)UiFormat(s_row_text[4],UI_ROW_TEXT_LEN,"Queue drop %lu / Write drop %lu / reason %d",(unsigned long)st.queue_drop,(unsigned long)st.write_drop,(int)st.reason);
  (void)UiFormat(s_row_text[5],UI_ROW_TEXT_LEN,"SD state %u / card %u / fault phase %u / FatFs %u",(unsigned int)st.sd_state,(unsigned int)st.card_type,(unsigned int)st.open_phase,(unsigned int)st.fatfs_result);
  if(st.session_id) { (void)UiFormat(s_row_text[6],UI_ROW_TEXT_LEN,"Start uptime %lu ms / finish %lu ms",(unsigned long)st.started_ms,(unsigned long)st.finished_ms); }else { (void)UiFormat(s_row_text[6],UI_ROW_TEXT_LEN,"No recording session"); }
  (void)UiFormat(s_row_text[7],UI_ROW_TEXT_LEN,"CSV schema 2 / %s",s_control_feedback);
  for(i=0U;i<8U;i++) { UiText(s_row_labels[i],s_row_text[i]); }
}

#if BUSINESS_ENABLE_LOCAL_OBSERVATION
/** @brief 本地双通道观察曲线及其控制。 */
static void Display_LvglLayoutObservation(void)
{
  App_ObservationStatus_t st;uint8_t i;
  (void)App_CopyObservation(&st,s_last_tick_ms);
  UiPanel(0U,8,62,784,272);
  s_page_info=UiLabel("",24,70,752,&lv_font_montserrat_14,UI_COLOR_ACCENT);
  (void)UiButton("Group >",24,100,120,34,UI_ACTION_OBSERVE_GROUP,0,0x173749);
  (void)UiButton(App_ObservationFieldInfo(st.field[0])->group==6U?"Set ref":"Field A >",154,100,120,34,App_ObservationFieldInfo(st.field[0])->group==6U?UI_ACTION_OBSERVE_REF:UI_ACTION_OBSERVE_FIELD,0,0x173749);
  (void)UiButton("Field B >",284,100,120,34,UI_ACTION_OBSERVE_FIELD,1,0x173749);
  (void)UiButton("Interval >",414,100,120,34,UI_ACTION_OBSERVE_INTERVAL,0,0x173749);
  (void)UiButton(st.running?"Stop":"Start",544,100,110,34,UI_ACTION_OBSERVE_RUN,0,0x214C36);
  (void)UiButton(st.running?(st.frozen?"Resume":"Freeze"):"Reset",664,100,116,34,UI_ACTION_OBSERVE_FREEZE,0,0x173749);
  lv_obj_set_pos(s_attitude_obj,20,136);lv_obj_set_size(s_attitude_obj,362,196);lv_obj_clear_flag(s_attitude_obj,LV_OBJ_FLAG_HIDDEN);
  for(i=0U;i<8U;i++) { s_row_labels[i]=UiLabel("",398,(lv_coord_t)(139+i*24),382,&lv_font_montserrat_12,UI_COLOR_TEXT); }
  Display_LvglUpdateObservation();
}
/** @brief 数据最多5Hz，统计继续；Freeze不改变控制或CSV状态。 */
static void Display_LvglUpdateObservation(void)
{
  App_ObservationStatus_t st;uint8_t ch,i;static const uint16_t intervals[3]={200U,500U,1000U};
  s_content_pending = 0U;
  s_observe_due_ms = s_last_tick_ms + 200U;
  (void)App_CopyObservation(&st,s_last_tick_ms);
  /* 复用固定池，不重建布局；Field A在Drift组绑定Set ref。 */
  for(i=0U;i<s_button_used;i++) {
    UiButton_t *button=&s_buttons[i];
    if(button->action==UI_ACTION_OBSERVE_RUN) { UiText(button->label,st.running?"Stop":"Start"); }
    else if(button->action==UI_ACTION_OBSERVE_FREEZE) { UiText(button->label,st.running?(st.frozen?"Resume":"Freeze"):"Reset"); }
    else if(button->action==UI_ACTION_OBSERVE_REF || (button->action==UI_ACTION_OBSERVE_FIELD && button->argument==0U)) {
      uint8_t reference=(uint8_t)(App_ObservationFieldInfo(st.field[0])->group==6U);
      button->action=reference?UI_ACTION_OBSERVE_REF:UI_ACTION_OBSERVE_FIELD;
      UiText(button->label,reference?"Set ref":"Field A >");
    }
  }
  (void)UiFormat(s_page_info_text,sizeof(s_page_info_text),"%s / %s / %u ms / s%lu / %s",st.running?"Running":"Stopped",st.frozen?"Plot frozen":"Live plot",(unsigned int)intervals[st.interval],(unsigned long)st.session_id,st.pending?"Request queued":(st.result==PX4LITE_OK?"Accepted":(st.result==PX4LITE_BUSY?"Stop before edit":"Not ready")));UiText(s_page_info,s_page_info_text);
  for(ch=0U;ch<2U;ch++) {
    const App_ObservationFieldInfo_t *info=App_ObservationFieldInfo(st.field[ch]);App_ObservationStats_t *stat=&st.stats[ch];uint8_t row=(uint8_t)(ch*3U);
    (void)UiFormat(s_row_text[row],UI_ROW_TEXT_LEN,"%c: %s [%s]%s / count %lu",ch?'B':'A',info->name,info->unit,info->angle?" unwrapped":"",(unsigned long)stat->count);
    if(stat->segment_count) { (void)UiFormat(s_row_text[row+1U],UI_ROW_TEXT_LEN,"Min %.2f / Max %.2f / Mean %.2f",(double)stat->minimum,(double)stat->maximum,(double)stat->mean); }
    else { (void)UiFormat(s_row_text[row+1U],UI_ROW_TEXT_LEN,"Min / Max / Mean N/A"); }
    if(stat->count) { (void)UiFormat(s_row_text[row+2U],UI_ROW_TEXT_LEN,"%s n%lu / missing %lu / age %lu ms",info->angle?"Segment":"Valid",(unsigned long)stat->segment_count,(unsigned long)stat->missing,(unsigned long)(s_last_tick_ms-stat->last_ms)); }
    else { (void)UiFormat(s_row_text[row+2U],UI_ROW_TEXT_LEN,"Missing %lu / age N/A",(unsigned long)stat->missing); }
  }
  if(st.drift_state==1U) { (void)UiFormat(s_row_text[6],UI_ROW_TEXT_LEN,"Drift N %.2f / E %.2f / dist %.2f m",(double)st.north_m,(double)st.east_m,(double)sqrtf(st.north_m*st.north_m+st.east_m*st.east_m)); }
  else { (void)UiFormat(s_row_text[6],UI_ROW_TEXT_LEN,"Drift %s",st.drift_state==3U?"Out of range":(st.reference_valid?"N/A":"Set ref required")); }
  (void)UiFormat(s_row_text[7],UI_ROW_TEXT_LEN,"%u/64 slots / separate A/B scales",(unsigned int)st.point_count);
  for(ch=0U;ch<8U;ch++) { UiText(s_row_labels[ch],s_row_text[ch]); }
  Display_ObservationUpdate(&st,s_attitude_obj);
}
#endif
/** @brief 通用 UART6 监视页，显示真实收发及错误计数。 */
static void Display_LvglLayoutSerial(void)
{
  uint8_t i;
  UiPanel(0U,8,62,784,272);
  s_page_info = UiLabel("UART6 / MAVLink",24,78,440,&lv_font_montserrat_14,UI_COLOR_ACCENT);
  (void)UiButton("Clear stats",640,68,136,36,UI_ACTION_SERIAL_CLEAR,0,0x173749);
#if PX4LITE_ENABLE_LOCAL_CAPTURE
  (void)UiButton("Frames >",486,68,140,36,UI_ACTION_SERIAL_CAPTURE,0,0x173749);
#endif
  for(i=0U;i<8U;i++) { s_row_labels[i]=UiLabel("",24,(lv_coord_t)(112+i*27),748,&lv_font_montserrat_14,UI_COLOR_TEXT); }
  Display_LvglUpdateSerial();
}
/**
 * @brief 显示完整串口配置及九项通用统计，不参与协议解析或实验判定。
 * @details 200 ms 更新、仅文本变化时重绘；计数按 uint32_t 差值处理回绕。
 * 最近活动基于同份快照时间；从未收发时 N/A，不把清零理解成从未活动。
 */
static void Display_LvglUpdateSerial(void)
{
  App_SerialMonitor_t v;
  uint32_t age;
  uint8_t i, ready;
  char rx_age[16] = {0}, tx_age[16] = {0};
  static const char * const parity[] = {"None","Even","Odd","N/A"};
  static const char * const flow[] = {"None","RTS","CTS","RTS/CTS","N/A"};
  s_content_pending = 0U;
  s_secondary_due_ms = s_last_tick_ms + 200U;
  ready = (uint8_t)(App_CopySerialMonitor(&v) == PX4LITE_OK);
  age = (int32_t)(s_last_tick_ms-v.measured_ms) > 0 ? s_last_tick_ms-v.measured_ms : 0U;
  if (ready && v.config_valid && age <= 1000U) {
    (void)UiFormat(s_row_text[0],UI_ROW_TEXT_LEN,"Baud rate: %lu bps   Data bits: %u   Stop bits: %s",(unsigned long)v.baud_bps,(unsigned int)v.data_bits,v.stop_bits_x2==2U?"1":(v.stop_bits_x2==4U?"2":"N/A"));
    (void)UiFormat(s_row_text[1],UI_ROW_TEXT_LEN,"Parity: %s   Flow control: %s",parity[v.parity<4U?v.parity:3U],flow[v.flow_control<5U?v.flow_control:4U]);
  } else {
    (void)UiFormat(s_row_text[0],UI_ROW_TEXT_LEN,"Baud rate: N/A   Data bits: N/A   Stop bits: N/A");
    (void)UiFormat(s_row_text[1],UI_ROW_TEXT_LEN,"Parity: N/A   Flow control: N/A");
  }
  if (ready) {
    (void)UiFormat(s_row_text[2],UI_ROW_TEXT_LEN,"RX bytes: %lu   Valid frames: %lu",(unsigned long)(v.rx_byte_count-s_serial_base.rx_bytes),(unsigned long)(v.rx_valid_frame_count-s_serial_base.rx_frames));
    (void)UiFormat(s_row_text[3],UI_ROW_TEXT_LEN,"TX complete bytes: %lu   Frames: %lu",(unsigned long)(v.tx_complete_byte_count-s_serial_base.tx_bytes),(unsigned long)(v.tx_complete_frame_count-s_serial_base.tx_frames));
    (void)UiFormat(s_row_text[4],UI_ROW_TEXT_LEN,"TX failures: %lu   RX frame errors: %lu",(unsigned long)(v.tx_failure_count-s_serial_base.tx_failures),(unsigned long)(v.rx_frame_error_count-s_serial_base.frame_errors));
    (void)UiFormat(s_row_text[5],UI_ROW_TEXT_LEN,"RX errors: %lu   Drops: %lu   Rearm: %lu",(unsigned long)(v.rx_uart_error_count-s_serial_base.uart_errors),(unsigned long)(v.rx_drop_count-s_serial_base.drops),(unsigned long)(v.rx_rearm_failure_count-s_serial_base.rearm));
    if (v.rx_seen) { (void)UiFormat(rx_age,sizeof(rx_age),"%lu ms",(unsigned long)(v.measured_ms-v.last_rx_ms)); }
    else { (void)UiFormat(rx_age,sizeof(rx_age),"N/A"); }
    if (v.tx_seen) { (void)UiFormat(tx_age,sizeof(tx_age),"%lu ms",(unsigned long)(v.measured_ms-v.last_tx_ms)); }
    else { (void)UiFormat(tx_age,sizeof(tx_age),"N/A"); }
    (void)UiFormat(s_row_text[6],UI_ROW_TEXT_LEN,"Last RX: %s   Last TX complete: %s",rx_age,tx_age);
    (void)UiFormat(s_row_text[7],UI_ROW_TEXT_LEN,"Counts: %s   Snapshot %s: %lu ms",s_serial_counts_cleared?"since clear":"since boot",age>1000U?"STALE":"age",(unsigned long)age);
  } else {
    (void)UiFormat(s_row_text[2],UI_ROW_TEXT_LEN,"RX bytes: N/A   Valid frames: N/A");
    (void)UiFormat(s_row_text[3],UI_ROW_TEXT_LEN,"TX complete bytes: N/A   Frames: N/A");
    (void)UiFormat(s_row_text[4],UI_ROW_TEXT_LEN,"TX failures: N/A   RX frame errors: N/A");
    (void)UiFormat(s_row_text[5],UI_ROW_TEXT_LEN,"RX errors: N/A   Drops: N/A   Rearm: N/A");
    (void)UiFormat(s_row_text[6],UI_ROW_TEXT_LEN,"Last RX: N/A   Last TX complete: N/A");
    (void)UiFormat(s_row_text[7],UI_ROW_TEXT_LEN,"UART6 monitor not ready");
  }
  for(i=0U;i<8U;i++) { UiText(s_row_labels[i],s_row_text[i]); }
}
#if PX4LITE_ENABLE_LOCAL_CAPTURE
/** @brief 本地原帧回看，复用固定控件池。 */
static void Display_LvglLayoutInspector(void)
{
  uint8_t i;
  UiPanel(0U,8,62,784,272);
  s_page_info=UiLabel("",24,72,748,&lv_font_montserrat_14,UI_COLOR_ACCENT);
  (void)UiButton(s_current_lvgl_page==DISPLAY_HMI_PAGE_NMEA?"Filter >":"Link/Dir",24,106,124,36,UI_ACTION_CAPTURE_SOURCE,0,0x173749);
  (void)UiButton("Start/Pause",158,106,128,36,UI_ACTION_CAPTURE_RUN,0,0x214C36);
  (void)UiButton("Clear",296,106,98,36,UI_ACTION_CAPTURE_CLEAR,0,0x173749);
  (void)UiButton("View >",404,106,126,36,UI_ACTION_CAPTURE_MODE,0,0x173749);
  (void)UiButton("Next",540,106,104,36,UI_ACTION_CAPTURE_NEXT,0,0x173749);
  (void)UiButton("Select",654,106,126,36,UI_ACTION_CAPTURE_SELECT,0,0x173749);
  for(i=0U;i<8U;i++) { s_row_labels[i]=UiLabel("",24,(lv_coord_t)(150+i*22),752,&lv_font_montserrat_14,UI_COLOR_TEXT); }
  Display_LvglUpdateInspector();
}

/**
 * @brief GNSS报文页只投影App提供的消息元数据及完整原字节，复用现有八行和按钮。
 * @details RX标题是常驻接收事实；暂停/选帧保留历史，两者不能互相冒充。
 *          NMEA保留ASCII+HEX，UBX只按完整线帧HEX分页，不解码payload。
 */
static void Display_LvglUpdateGnssFrames(const App_CaptureStatus_t *status)
{
  uint8_t i;
  uint32_t now_ms=s_last_tick_ms;
  const char *rx;
  rx=UiGnssRxProtocol(status,now_ms);
  if (s_selected_session!=status->session_id) {
    s_selected_ready=0U;s_inspector_page=0U;s_inspector_row=0U;s_selected_session=status->session_id;
  }
  if (s_inspector_mode>1U) { s_inspector_mode=0U; }
  s_row_written=0U;
  for (i=0U;i<8U;i++) {
    const lv_font_t *font=&display_lvgl_numeric_14;
    if (s_inspector_mode==1U && s_selected_ready && i>=2U && i<6U &&
        (s_selected_capture.gnss.protocol!=PX4LITE_GNSS_PROTOCOL_NMEA || i>=4U)) { font=&display_lvgl_hex_14; }
    if (lv_obj_get_style_text_font(s_row_labels[i],0)!=font) { lv_obj_set_style_text_font(s_row_labels[i],font,0); }
  }
  if (s_inspector_mode==0U) {
    uint8_t first=(uint8_t)((s_inspector_row/4U)*4U);
    if (s_inspector_row>=status->summary_count) { s_inspector_row=0U;first=0U; }
    (void)UiFormat(s_row_text[0],UI_ROW_TEXT_LEN,"Count %lu / stored %u / overwrite %lu / drop %lu / summary drop %lu",(unsigned long)status->count,(unsigned)status->stored_count,(unsigned long)status->overwritten,(unsigned long)status->capture_drops,(unsigned long)status->summary_drops);
    (void)UiFormat(s_row_text[1],UI_ROW_TEXT_LEN,"Reject %lu / %u keys / %s",(unsigned long)status->rejected,(unsigned)status->summary_count,s_control_feedback);
    for (i=0U;i<4U;i++) {
      App_CaptureSummary_t row;
      if (App_CopyCaptureSummaryRow(status->session_id,(uint8_t)(first+i),&row)==PX4LITE_OK) {
        uint32_t span=row.last_ms-row.first_ms;
        const char *name=UiGnssFrameName(row.system_id,row.component_id,row.msg_id,(uint8_t)row.msg_id);
        if (span && row.count>1U) {
          (void)UiFormat(s_row_text[i+2U],UI_ROW_TEXT_LEN,"%s %s n%lu / avg %.2fHz / age%lums",first+i==s_inspector_row?">":" ",name,(unsigned long)row.count,(double)(row.count-1U)*1000.0/(double)span,(unsigned long)UiGnssAge(now_ms,row.last_ms));
        } else {
          (void)UiFormat(s_row_text[i+2U],UI_ROW_TEXT_LEN,"%s %s n%lu / avg N/A / Raw #%lu",first+i==s_inspector_row?">":" ",name,(unsigned long)row.count,(unsigned long)row.latest_token);
        }
      }
    }
    if (!status->summary_count) {
      (void)UiFormat(s_row_text[2],UI_ROW_TEXT_LEN,"%s",status->running?"No matching captured frames yet":"No stored frames / press Start to capture");
    }
    if (!(status->gnss_seen_mask&3U)) {
      (void)UiFormat(s_row_text[6],UI_ROW_TEXT_LEN,"No valid NMEA/UBX frame received yet");
    } else if (!strcmp(rx,"Stale")) {
      (void)UiFormat(s_row_text[6],UI_ROW_TEXT_LEN,"RX stale (>3s) / stored capture is history");
    } else {
      (void)UiFormat(s_row_text[6],UI_ROW_TEXT_LEN,"RX %s / %s",rx,status->running?"Messages: select a row for Raw":"Paused capture: showing stored history");
    }
    (void)UiFormat(s_row_text[7],UI_ROW_TEXT_LEN,"Filter change pauses a new session; press Start");
  } else if (!s_selected_ready) {
    (void)UiFormat(s_row_text[0],UI_ROW_TEXT_LEN,"No selected GNSS frame / use Messages then Select");
  } else {
    App_GnssCapturedFrame_t *frame=&s_selected_capture.gnss;
    if (!frame->length || frame->length>sizeof(frame->bytes) ||
        (frame->protocol!=PX4LITE_GNSS_PROTOCOL_NMEA && frame->protocol!=PX4LITE_GNSS_PROTOCOL_UBX)) {
      s_selected_ready=0U;
      (void)UiFormat(s_row_text[0],UI_ROW_TEXT_LEN,"Selected GNSS frame unavailable");
    } else {
      uint16_t step=frame->protocol==PX4LITE_GNSS_PROTOCOL_NMEA?32U:64U;
      uint8_t pages=(uint8_t)((frame->length+step-1U)/step);
      uint16_t first=(uint16_t)((s_inspector_page%pages)*step);
      uint16_t end=(uint16_t)(first+step<frame->length?first+step-1U:frame->length-1U);
      const char *name=UiGnssFrameName(frame->protocol,frame->class_id,frame->message_id,frame->nmea_type);
      if (frame->protocol==PX4LITE_GNSS_PROTOCOL_NMEA) {
        (void)UiFormat(s_row_text[0],UI_ROW_TEXT_LEN,"Selected #%lu %s / %uB / checksum %s",(unsigned long)frame->token,name,(unsigned)frame->length,frame->checksum_valid?"OK":"BAD/missing");
      } else {
        (void)UiFormat(s_row_text[0],UI_ROW_TEXT_LEN,"Selected #%lu %s / class %02X id %02X / %uB / checksum %s",(unsigned long)frame->token,name,(unsigned)frame->class_id,(unsigned)frame->message_id,(unsigned)frame->length,frame->checksum_valid?"OK":"BAD");
      }
      (void)UiFormat(s_row_text[1],UI_ROW_TEXT_LEN,"Received %lums / age%lums / bytes %u..%u / page %u/%u",(unsigned long)frame->time_ms,(unsigned long)UiGnssAge(now_ms,frame->time_ms),(unsigned)first,(unsigned)end,(unsigned)(s_inspector_page%pages)+1U,(unsigned)pages);
      if (frame->protocol==PX4LITE_GNSS_PROTOCOL_NMEA) {
        for (i=0U;i<2U;i++) {
          uint16_t at=(uint16_t)(first+i*16U);
          if (at>=frame->length) { break; }
          UiRawLine((uint8_t)(2U+i),at,frame->bytes,frame->length,1U);
          UiRawLine((uint8_t)(4U+i),at,frame->bytes,frame->length,0U);
        }
      } else {
        for (i=0U;i<4U;i++) {
          uint16_t at=(uint16_t)(first+i*16U);
          if (at>=frame->length) { break; }
          UiRawLine((uint8_t)(2U+i),at,frame->bytes,frame->length,0U);
        }
      }
      (void)UiFormat(s_row_text[6],UI_ROW_TEXT_LEN,"Selected frame is history; RX title is current link");
      (void)UiFormat(s_row_text[7],UI_ROW_TEXT_LEN,"%s",s_control_feedback);
    }
  }
  (void)UiFormat(s_page_info_text,sizeof(s_page_info_text),"%s RX %s / %s / s%lu",UiGnssFilterName(status->filter),rx,status->pending?"Request queued":(status->running?"Capturing":"Paused"),(unsigned long)status->session_id);
  UiText(s_page_info,s_page_info_text);
  UiRowsFinish(8U,"");
}

/** @brief 一个稳定选帧副本分别投影Messages/Raw/Decoded；GNSS独立使用双协议两模式。 */
static void Display_LvglUpdateInspector(void)
{
  App_CaptureStatus_t status;
  uint8_t i, title_written = 0U;
  static const char * const sources[5]={"LoRa RX","LoRa TX","RPi RX","RPi TX","NMEA"};
  static const char * const views[3]={"Messages","Raw","Decoded"};
  static const char * const stages[7]={"Submitting","Queued","UART done","Module idle","Error","RX valid","Timeout"};
  s_content_pending = 0U;
  s_secondary_due_ms = s_last_tick_ms + (s_inspector_mode ? 200U : 1000U);
  memset(&status,0,sizeof(status));
  if (App_CopyCaptureStatus(&status)!=PX4LITE_OK) {
    s_row_written=0U;
    (void)UiFormat(s_page_info_text,sizeof(s_page_info_text),"Capture status unavailable");
    (void)UiFormat(s_row_text[0],UI_ROW_TEXT_LEN,"Capture service unavailable / no live RX claim");
    UiText(s_page_info,s_page_info_text);UiRowsFinish(8U,"");return;
  }
  if (status.source==PX4LITE_CAPTURE_GNSS) { Display_LvglUpdateGnssFrames(&status);return; }
  /* 原始HEX行稳定字节列；切回Messages/Decoded必须恢复普通数字等宽字体。 */
  for (i = 0U; i < 8U; i++) {
    const lv_font_t *font = &display_lvgl_numeric_14;
    if (s_inspector_mode == 1U &&
        ((status.source == PX4LITE_CAPTURE_NMEA && i >= 4U && i < 6U) ||
         (status.source != PX4LITE_CAPTURE_NMEA && i >= 2U && i < 6U))) {
      font = &display_lvgl_hex_14;
    }
    if (lv_obj_get_style_text_font(s_row_labels[i], 0) != font) {
      lv_obj_set_style_text_font(s_row_labels[i], font, 0);
    }
  }
  if(s_selected_session!=status.session_id) { s_selected_ready=0U;s_inspector_page=0U;s_inspector_row=0U;s_selected_session=status.session_id; }
  s_row_written = 0U;
  if(s_inspector_mode==0U) {
    uint8_t first=(uint8_t)((s_inspector_row/4U)*4U);
    if(s_inspector_row>=status.summary_count) { s_inspector_row=0U;first=0U; }
    (void)UiFormat(s_row_text[0],UI_ROW_TEXT_LEN,"Count %lu / stored %u / overwrite %lu / drop %lu / summary drop %lu",(unsigned long)status.count,(unsigned int)status.stored_count,(unsigned long)status.overwritten,(unsigned long)status.capture_drops,(unsigned long)status.summary_drops);
    (void)UiFormat(s_row_text[1],UI_ROW_TEXT_LEN,"Reject %lu / %u keys / %s",(unsigned long)status.rejected,(unsigned int)status.summary_count,s_control_feedback);
    for(i=0U;i<4U;i++) {
      App_CaptureSummary_t row;
      if(App_CopyCaptureSummaryRow(status.session_id,(uint8_t)(first+i),&row)==PX4LITE_OK) {
        uint32_t span=row.last_ms-row.first_ms;
        if(span && row.count>1U) { (void)UiFormat(s_row_text[i+2U],UI_ROW_TEXT_LEN,"%s %u/%u msg%lu n%lu avg %.2fHz age%lums",first+i==s_inspector_row?">":" ",(unsigned int)row.system_id,(unsigned int)row.component_id,(unsigned long)row.msg_id,(unsigned long)row.count,(double)(row.count-1U)*1000.0/(double)span,(unsigned long)(s_last_tick_ms-row.last_ms)); }
        else if(row.count) { (void)UiFormat(s_row_text[i+2U],UI_ROW_TEXT_LEN,"%s %u/%u msg%lu n%lu avg N/A age%lums",first+i==s_inspector_row?">":" ",(unsigned int)row.system_id,(unsigned int)row.component_id,(unsigned long)row.msg_id,(unsigned long)row.count,(unsigned long)(s_last_tick_ms-row.last_ms)); }
        else { (void)UiFormat(s_row_text[i+2U],UI_ROW_TEXT_LEN,"%s %u/%u msg%lu n0 avg/age N/A / attempt Raw",first+i==s_inspector_row?">":" ",(unsigned int)row.system_id,(unsigned int)row.component_id,(unsigned long)row.msg_id); }
      }
    }
    if(status.source==PX4LITE_CAPTURE_LORA_TX || status.source==PX4LITE_CAPTURE_RPI_TX) {
      (void)UiFormat(s_row_text[6],UI_ROW_TEXT_LEN,"TX Attempt %lu / Timeout %lu / Error %lu",(unsigned long)status.tx_attempts,(unsigned long)status.tx_timeouts,(unsigned long)status.tx_errors);
    } else { (void)UiFormat(s_row_text[6],UI_ROW_TEXT_LEN,"%s",s_control_feedback); }
    { Px4Lite_CommDebugInfo_t comm; App_GetCommStats(&comm); (void)UiFormat(s_row_text[7],UI_ROW_TEXT_LEN,"LoRa CRC %lu / queue drop %lu / DMA overflow %lu",(unsigned long)comm.crc_error_count,(unsigned long)comm.rx_drop_count,(unsigned long)comm.rx_overflow_count); }
  } else if(!s_selected_ready) { (void)UiFormat(s_row_text[0],UI_ROW_TEXT_LEN,"No selected frame / use Messages then Select"); }
  else if(s_inspector_mode==1U) {
    App_CaptureFrame_t *frame=&s_selected_capture.mav;
    uint8_t stage=frame->stage;
    uint8_t in_ring=(uint8_t)(App_CopyCapturedStage(frame->session_id,frame->token,&stage)==PX4LITE_OK);
    uint8_t pages=(uint8_t)((frame->length+63U)/64U);
    uint16_t first=(uint16_t)((s_inspector_page%pages)*64U);
    (void)UiFormat(s_row_text[0],UI_ROW_TEXT_LEN,"#%lu msg%lu sys%u comp%u seq%u / %uB / MAV%u",(unsigned long)frame->token,(unsigned long)frame->msg_id,(unsigned int)frame->system_id,(unsigned int)frame->component_id,(unsigned int)frame->sequence,(unsigned int)frame->length,frame->bytes[0]==0xFD?2U:1U);
    frame->stage=stage;
    (void)UiFormat(s_row_text[1],UI_ROW_TEXT_LEN,"%s%s / age%lums / bytes %u..%u / page%u/%u",stages[stage<7U?stage:4U],in_ring?"":" (slot overwritten)",(unsigned long)(s_last_tick_ms-frame->time_ms),(unsigned int)first,(unsigned int)((first+64U<frame->length)?first+63U:frame->length-1U),(unsigned int)(s_inspector_page%pages)+1U,(unsigned int)pages);
    for(i=0U;i<4U;i++) {
      uint16_t at=(uint16_t)(first+i*16U);
      if(at>=frame->length) { break; }
      UiRawLine((uint8_t)(2U+i),at,frame->bytes,frame->length,0U);
    }
    (void)UiFormat(s_row_text[6],UI_ROW_TEXT_LEN,"Signature %s / verification not performed",(frame->flags&1U)?"present":"absent");
    (void)UiFormat(s_row_text[7],UI_ROW_TEXT_LEN,"%s / local TX stage does not confirm peer RX",s_control_feedback);
  } else {
    App_DecodedPage_t decoded;
    if(App_DecodeCapturedFrame(&s_selected_capture.mav,s_inspector_page,&decoded)==PX4LITE_OK) {
      (void)UiFormat(s_page_info_text,sizeof(s_page_info_text),"%s / # %lu / page %u/%u",decoded.name,(unsigned long)s_selected_capture.mav.token,(unsigned int)decoded.page+1U,(unsigned int)decoded.page_count);title_written = 1U;
      for(i=0U;i<decoded.row_count;i++) { (void)UiFormat(s_row_text[i],UI_ROW_TEXT_LEN,"%s",decoded.rows[i]); }
    }
  }
  if (!title_written) {
  (void)UiFormat(s_page_info_text,sizeof(s_page_info_text),"%s / %s / %s / s%lu",views[s_inspector_mode],sources[status.source],status.pending?"Request queued":(status.running?"Capturing":"Paused"),(unsigned long)status.session_id);
  }
  UiText(s_page_info, s_page_info_text);
  UiRowsFinish(8U, "");
}

#endif
/** @brief 刷新活动告警摘要及分页视图；读失败不呈现无告警。 */
static void Display_LvglUpdateAlarms(void)
{
  uint8_t i, rows, offset, first_row = 0U;
  if (s_alarm_available) { (void)UiFormat(s_alarm_header_text, sizeof(s_alarm_header_text), "Alarms %u", (unsigned int)s_alarm_count); }
  else { (void)UiFormat(s_alarm_header_text, sizeof(s_alarm_header_text), "Alarms N/A"); }
  UiText(s_alarm_header, s_alarm_header_text);
  if (s_current_lvgl_page == DISPLAY_HMI_PAGE_SELF_CHECK) { rows = 4U; }
  else if (s_current_lvgl_page == DISPLAY_HMI_PAGE_ALARM) { rows = 5U; }
  else if (s_row_labels[UI_ALARM_SUMMARY_ROW]) {
    first_row = UI_ALARM_SUMMARY_ROW;
    rows = UI_ALARM_SUMMARY_COUNT;
  } else { return; }
  if (s_alarm_offset >= s_alarm_count) { s_alarm_offset = 0U; }
  offset = (s_current_lvgl_page == DISPLAY_HMI_PAGE_ALARM) ? s_alarm_offset : 0U;
  for (i = 0U; i < rows; i++) {
    uint8_t index = (uint8_t)(offset + i);
    uint8_t slot = (uint8_t)(first_row + i);
    if (!s_alarm_available) { (void)UiFormat(s_row_text[slot], UI_ROW_TEXT_LEN, "%s", i ? "" : "N/A - unavailable"); }
    else if (index < s_alarm_count) {
      uint16_t source = (uint16_t)(s_alarm_packed[index] >> 16);
      uint16_t fault = (uint16_t)s_alarm_packed[index];
      const App_AlarmRecord_t *detail = 0;
      uint16_t j;
      if (rows == 5U) {
        for (j = 0U; j < PX4LITE_MODULE_COUNT; j++) {
          const App_AlarmRecord_t *candidate = &s_alarm_details.records[j];
          if (candidate->active && candidate->source_id == source && candidate->fault_code == fault) { detail = candidate; break; }
        }
      }
      if ((rows == 5U) && detail) {
        uint32_t seconds = detail->raised_ms / 1000U;
        (void)UiFormat(s_row_text[slot], UI_ROW_TEXT_LEN, "0x%04X %s %s  %s\nUptime %02lu:%02lu:%02lu",
          (unsigned int)fault, (source < PX4LITE_MODULE_COUNT) ? s_module_names[source] : "System",
          UiSeverity(detail->severity), App_GetFaultReasonText(fault),
          (unsigned long)(seconds / 3600U), (unsigned long)((seconds / 60U) % 60U), (unsigned long)(seconds % 60U));
      } else {
        (void)UiFormat(s_row_text[slot], UI_ROW_TEXT_LEN, "0x%04X %s%s%s%s", (unsigned int)fault,
          (source < PX4LITE_MODULE_COUNT) ? s_module_names[source] : "System",
          (rows == 4U) ? "\n" : "  ", App_GetFaultReasonText(fault), (rows == 5U) ? "\nUptime N/A" : "");
      }
    } else { (void)UiFormat(s_row_text[slot], UI_ROW_TEXT_LEN, "%s", i ? "" : "No active alarms"); }
    UiText(s_row_labels[slot], s_row_text[slot]);
  }
  if (s_current_lvgl_page == DISPLAY_HMI_PAGE_ALARM) {
    (void)UiFormat(s_page_info_text, sizeof(s_page_info_text), "%u-%u / %u",
      s_alarm_count ? (unsigned int)(offset + 1U) : 0U,
      (unsigned int)(((uint16_t)offset + rows < s_alarm_count) ? offset + rows : s_alarm_count), (unsigned int)s_alarm_count);
    UiText(s_page_info, s_page_info_text);
  }
}

/** @brief 生成自检状态灯的文字与颜色；SD 仅在已挂载时显示可用，诊断页仍保留原始状态。 */
static const char *UiSelfCheckIndicator(Px4Lite_ModuleId_t id, Px4Lite_Result_t result,
                                        Px4Lite_State_t state, uint32_t *color)
{
  if (id == PX4LITE_MODULE_STORAGE) {
    if (result == PX4LITE_OK && Display_MapStorageStateValue(state) == 2U) {
      *color = 0x59CC8A;
      return "READY";
    }
    *color = UI_COLOR_ERROR;
    return "NOT READY";
  }
  *color = UI_COLOR_MUTED;
  if (result != PX4LITE_OK) { return "N/A"; }
  if (state == PX4LITE_STATE_ONLINE) { *color = 0x59CC8A; }
  else if (state == PX4LITE_STATE_STARTING || state == PX4LITE_STATE_DEGRADED) { *color = UI_COLOR_WARN; }
  else if (state == PX4LITE_STATE_OFFLINE || state == PX4LITE_STATE_FAILED) { *color = UI_COLOR_ERROR; }
  return UiModuleState(state);
}

/** @brief 初次显示与周期刷新共用同一快照映射，避免切回页面时露出上次的灯色。 */
static void UiUpdateSelfCheckIndicator(uint8_t index)
{
  Px4Lite_ModuleStatus_t status;
  uint32_t color;
  Px4Lite_ModuleId_t id = s_modules[index].id;
  Px4Lite_Result_t result = App_GetModuleStatus(id, &status);
  const char *state = UiSelfCheckIndicator(id, result,
      result == PX4LITE_OK ? status.state : PX4LITE_STATE_UNINITIALIZED, &color);
  if (s_state_text[index] != state) {
    s_state_text[index] = state;
    UiText(s_state_labels[index], state);
    lv_obj_set_style_bg_color(s_dots[index], lv_color_hex(color), 0);
  }
}

/** @brief 读取当前活动页面的模块快照，仅在诊断页格式化详细状态。 */
static void Display_LvglUpdateModules(void)
{
  uint8_t i;
  Px4Lite_ModuleStatus_t status;
  if (s_current_lvgl_page == DISPLAY_HMI_PAGE_SELF_CHECK) {
    for (i = 0U; i < UI_STATUS_COUNT; i++) {
      UiUpdateSelfCheckIndicator(i);
    }
  } else if (s_current_lvgl_page == DISPLAY_HMI_PAGE_DIAGNOSTICS) {
    if (s_diag_view != 0U) {
      App_RuntimeSnapshot_t resources;
      (void)App_CopyRuntimeStats(&resources, s_last_tick_ms);
      (void)UiFormat(s_runtime_text, sizeof(s_runtime_text), "Resources / Tasks  age %lums  register errors %lu",
        (unsigned long)(s_last_tick_ms - resources.measured_ms), (unsigned long)resources.registration_errors);
      UiText(s_runtime_label, s_runtime_text);
      UiText(s_page_info, s_diag_view == 1U ? "Heap / LVGL / Timing / Production counters" : "Task / cfg word / min word / age / margin");
      for (i = 0U; i < 6U; i++) {
        if (s_diag_view == 2U) {
          App_TaskRuntime_t row;
          if (App_CopyTaskRuntime((uint8_t)(s_diag_offset + i), &row, s_last_tick_ms) == PX4LITE_OK) {
            if (row.measured) { (void)UiFormat(s_row_text[i], UI_ROW_TEXT_LEN, "%s  cfg %uW  min %uW  age %lus  %s", row.name,
              (unsigned int)row.configured_words, (unsigned int)row.minimum_free_words,
              (unsigned long)((s_last_tick_ms - row.measured_ms) / 1000U), row.warning ? "WARN" : "OK"); }
            else { (void)UiFormat(s_row_text[i], UI_ROW_TEXT_LEN, "%s  cfg %uW  unmeasured", row.name, (unsigned int)row.configured_words); }
          } else { (void)UiFormat(s_row_text[i], UI_ROW_TEXT_LEN, "%s", ""); }
        } else {
          switch (i) {
            case 0: (void)UiFormat(s_row_text[i], UI_ROW_TEXT_LEN, "RTOS heap %luB / free %luB / min %luB", (unsigned long)resources.heap_total, (unsigned long)resources.heap_free, (unsigned long)resources.heap_minimum); break;
            case 1: (void)UiFormat(s_row_text[i], UI_ROW_TEXT_LEN, "LVGL used %luB / sample max %luB / block %luB / frag %u%%", (unsigned long)resources.display.lvgl_used, (unsigned long)resources.display.lvgl_peak, (unsigned long)resources.display.lvgl_max_free, (unsigned int)resources.display.lvgl_fragmentation); break;
            case 2: (void)UiFormat(s_row_text[i], UI_ROW_TEXT_LEN, "Display whole %luus / max %luus / overruns %lu", (unsigned long)resources.display.service_us, (unsigned long)resources.display.service_max_us, (unsigned long)resources.display.overruns); break;
            case 3: (void)UiFormat(s_row_text[i], UI_ROW_TEXT_LEN, "Render %luus max %luus / Flush %luus max %luus", (unsigned long)resources.display.render_us, (unsigned long)resources.display.render_max_us, (unsigned long)resources.display.flush_us, (unsigned long)resources.display.flush_max_us); break;
            case 4: (void)UiFormat(s_row_text[i], UI_ROW_TEXT_LEN, "IMU FIFO %u / peak %u / ovf %lu / sensor max %luus", (unsigned int)resources.imu_count, (unsigned int)resources.imu_peak, (unsigned long)resources.imu_overflows, (unsigned long)resources.sensor_service_max_us); break;
            default: (void)UiFormat(s_row_text[i], UI_ROW_TEXT_LEN, "RX drop %lu / DMA ovf %lu / comm gap %lums / work max %luus", (unsigned long)resources.rx_drops, (unsigned long)resources.rx_overflows, (unsigned long)resources.comm_period_max_ms, (unsigned long)resources.comm_service_max_us); break;
          }
        }
        UiText(s_row_labels[i], s_row_text[i]);
      }
      return;
    }
    Display_RuntimeStatus_t runtime;
    Display_LvglGetStatus(&runtime);
    (void)UiFormat(s_runtime_text, sizeof(s_runtime_text), "LCD %s  Touch %s  retries %lu  error %u",
      runtime.display_ready ? "ready" : "N/A", runtime.touch_ready ? "ready" : "N/A",
      (unsigned long)runtime.touch_recovery_count, (unsigned int)runtime.touch_last_error);
    UiText(s_runtime_label, s_runtime_text);
    (void)UiFormat(s_page_info_text, sizeof(s_page_info_text), "Module / state / fault / age / errors / recoveries");
    UiText(s_page_info, s_page_info_text);
    for (i = 0U; i < 6U; i++) {
      uint8_t id = (uint8_t)(s_diag_offset + i);
      if (id < PX4LITE_MODULE_COUNT && App_GetModuleStatus((Px4Lite_ModuleId_t)id, &status) == PX4LITE_OK) {
        (void)UiFormat(s_row_text[i], UI_ROW_TEXT_LEN, "%s  %s  0x%04X\nage %lus  errors %lu  recoveries %u",
          s_module_names[id], UiModuleState(status.state), (unsigned int)status.fault_code,
          (unsigned long)((s_last_tick_ms - status.state_since_ms) / 1000U), (unsigned long)status.error_count,
          (unsigned int)status.recovery_count);
      } else { (void)UiFormat(s_row_text[i], UI_ROW_TEXT_LEN, "%s", (id < PX4LITE_MODULE_COUNT) ? "N/A" : ""); }
      UiText(s_row_labels[i], s_row_text[i]);
    }
  }
}

/** @brief 仅在定位或速度域有效时显示相应年龄与航迹角，冻结时保留屏幕当前读数。 */
static void Display_LvglUpdateGnssReadings(void)
{
  App_GnssDetails_t gnss;
  Px4Lite_Result_t result = App_CopyGnssDetails(&gnss, s_last_tick_ms);
  if (result == PX4LITE_OK && (gnss.valid_mask & PX4LITE_GNSS_VALID_POSITION)) {
    (void)UiFormat(s_row_text[0], UI_ROW_TEXT_LEN, "Position age %lu ms",
                   (unsigned long)Display_LvglGnssFieldAge(s_last_tick_ms, gnss.position_update_ms));
  } else { (void)UiFormat(s_row_text[0], UI_ROW_TEXT_LEN, "Position age N/A"); }
  if (result == PX4LITE_OK && (gnss.valid_mask & PX4LITE_GNSS_VALID_VELOCITY)) {
    (void)UiFormat(s_row_text[1], UI_ROW_TEXT_LEN, "Course %.2f deg", (double)gnss.heading_deg100 / 100.0);
  } else { (void)UiFormat(s_row_text[1], UI_ROW_TEXT_LEN, "Course N/A"); }
  UiText(s_row_labels[0], s_row_text[0]);
  UiText(s_row_labels[1], s_row_text[1]);
}

/** @brief 六轴与年龄出自同一个新鲜 IMU 样本，更新节拍独立于姿态仪。 */
static void Display_LvglUpdateImuReadings(void)
{
  App_ImuSnapshot_t imu;
  if (App_CopyImuLatest(&imu, s_last_tick_ms) == PX4LITE_OK) {
    (void)UiFormat(s_row_text[0], UI_ROW_TEXT_LEN, "Accel mg   X %ld   Y %ld   Z %ld",
                   (long)imu.accel_mg[0], (long)imu.accel_mg[1], (long)imu.accel_mg[2]);
    (void)UiFormat(s_row_text[1], UI_ROW_TEXT_LEN, "Gyro mdps   X %ld   Y %ld   Z %ld",
                   (long)imu.gyro_mdps[0], (long)imu.gyro_mdps[1], (long)imu.gyro_mdps[2]);
    (void)UiFormat(s_row_text[2], UI_ROW_TEXT_LEN, "Sample age %lu ms   Interval %u us",
                   (unsigned long)Px4Lite_ElapsedMs(s_last_tick_ms, imu.header.sample_time_ms), (unsigned int)imu.sample_period_us);
  } else {
    (void)UiFormat(s_row_text[0], UI_ROW_TEXT_LEN, "Accel mg   N/A");
    (void)UiFormat(s_row_text[1], UI_ROW_TEXT_LEN, "Gyro mdps   N/A");
    (void)UiFormat(s_row_text[2], UI_ROW_TEXT_LEN, "Sample age N/A");
  }
  UiText(s_row_labels[0], s_row_text[0]);
  UiText(s_row_labels[1], s_row_text[1]);
  UiText(s_row_labels[2], s_row_text[2]);
}

/** @brief 按活动模块原位刷新；模块状态保持实时，GNSS 和 IMU 扩展读数遵循冻结。 */
static void Display_LvglUpdateExperimentModule(Px4Lite_ModuleId_t module)
{
  Px4Lite_ModuleStatus_t status;
  Px4Lite_Result_t result = App_GetModuleStatus(module, &status);
  const char *state = result == PX4LITE_OK ? UiModuleState(status.state) : "N/A";
  uint8_t ready = (uint8_t)(result == PX4LITE_OK &&
                    (status.state == PX4LITE_STATE_ONLINE || status.state == PX4LITE_STATE_DEGRADED));

  s_next_module_page_ms = s_last_tick_ms + 200U;
  if (result == PX4LITE_OK && status.fault_code != PX4LITE_FAULT_NONE) {
    (void)UiFormat(s_page_info_text, sizeof(s_page_info_text), "Status: %s   Fault 0x%04X", state, (unsigned int)status.fault_code);
  } else { (void)UiFormat(s_page_info_text, sizeof(s_page_info_text), "Status: %s", state); }
  UiText(s_page_info, s_page_info_text);

  if (module == PX4LITE_MODULE_GNSS) {
    if (!s_observation_frozen) { Display_LvglUpdateGnssReadings(); }
  } else if (module == PX4LITE_MODULE_IMU) {
    if (!s_observation_frozen) { Display_LvglUpdateImuReadings(); }
  } else if (module == PX4LITE_MODULE_BARO) {
    if (ready && s_value_valid[DISPLAY_HMI_VAR_PRESSURE]) {
      (void)UiFormat(s_row_text[0], UI_ROW_TEXT_LEN, "Sample age %lu ms", (unsigned long)Px4Lite_ElapsedMs(s_last_tick_ms, status.last_valid_ms));
    } else { (void)UiFormat(s_row_text[0], UI_ROW_TEXT_LEN, "Sample age N/A"); }
    if (result == PX4LITE_OK) {
      (void)UiFormat(s_row_text[1], UI_ROW_TEXT_LEN, "Read errors %lu   Recoveries %u",
                     (unsigned long)status.error_count, (unsigned int)status.recovery_count);
    } else { (void)UiFormat(s_row_text[1], UI_ROW_TEXT_LEN, "Read errors N/A   Recoveries N/A"); }
    UiText(s_row_labels[0], s_row_text[0]);
    UiText(s_row_labels[1], s_row_text[1]);
  } else {
    uint32_t submitted = s_module_experiment.remote_id_submitted_count;
    (void)UiFormat(s_row_text[0], UI_ROW_TEXT_LEN, "%lu", (unsigned long)submitted);
    if (result == PX4LITE_OK) {
      (void)UiFormat(s_row_text[1], UI_ROW_TEXT_LEN, "TX errors: %lu   DMA busy: %lu",
                     (unsigned long)status.error_count, (unsigned long)status.drop_count);
    } else { (void)UiFormat(s_row_text[1], UI_ROW_TEXT_LEN, "TX errors: N/A   DMA busy: N/A"); }
    if (ready && submitted) {
      (void)UiFormat(s_row_text[2], UI_ROW_TEXT_LEN, "Last submit %lu ms ago", (unsigned long)Px4Lite_ElapsedMs(s_last_tick_ms, status.last_valid_ms));
    } else { (void)UiFormat(s_row_text[2], UI_ROW_TEXT_LEN, "Last submit N/A"); }
    UiText(s_row_labels[0], s_row_text[0]);
    UiText(s_row_labels[1], s_row_text[1]);
    UiText(s_row_labels[2], s_row_text[2]);
  }
}

/** @brief 展示实际无线参数，读回无效时清除各参数行；重试期间保留最近一次失败原因。 */
static void UiCommRadioReadback(const Px4Lite_LoRaConfig_t *config, const char * const *result_names)
{
  static const char * const uart_formats[] = {"8N1", "8O1", "8E1"};
  uint8_t row;
  if (config->channel_known) {
    (void)UiFormat(s_row_text[3], UI_ROW_TEXT_LEN, "Actual CH %u / %lu.%03lu MHz",
                   (unsigned int)config->channel, (unsigned long)(config->center_khz / 1000U),
                   (unsigned long)(config->center_khz % 1000U));
    (void)UiFormat(s_row_text[4], UI_ROW_TEXT_LEN, "UART %lu %s / Air %u.%u kbps",
                   (unsigned long)config->uart_baud, uart_formats[config->uart_format],
                   (unsigned int)(config->air_bps / 1000U), (unsigned int)((config->air_bps % 1000U) / 100U));
    (void)UiFormat(s_row_text[5], UI_ROW_TEXT_LEN, "TX power %u dBm / Packet %u B",
                   (unsigned int)config->tx_power_dbm, (unsigned int)config->packet_bytes);
    (void)UiFormat(s_row_text[6], UI_ROW_TEXT_LEN, "Addr %u / NETID %u / %s",
                   (unsigned int)config->radio_address, (unsigned int)config->net_id,
                   config->fixed_transmission ? "Fixed" : "Transparent");
  } else {
    if (config->busy && config->completed_result >= 4U) {
      (void)UiFormat(s_row_text[3], UI_ROW_TEXT_LEN, "Actual CH N/A / Busy (last: %s)",
                     result_names[config->completed_result]);
    } else {
      (void)UiFormat(s_row_text[3], UI_ROW_TEXT_LEN, "Actual CH N/A / %s", result_names[config->result]);
    }
    (void)UiFormat(s_row_text[4], UI_ROW_TEXT_LEN, "Radio settings N/A");
    (void)UiFormat(s_row_text[5], UI_ROW_TEXT_LEN, "%s", "");
    (void)UiFormat(s_row_text[6], UI_ROW_TEXT_LEN, "%s", "");
  }
  for (row = 3U; row <= 6U; row++) { UiText(s_row_labels[row], s_row_text[row]); }
}

/** @brief 原位更新本机链路、自动接收的当前对端及教学发送配置。 */
static void Display_LvglUpdateComm(void)
{
  static const char * const results[]={"STOPPED","RUNNING","Queued","No data","Rate limit","Unavailable","Config busy","Profile mismatch","Error"};
  static const char * const address[]={"Idle","Writing","Saved","Full","Motor lock","Error"};
  static const char * const radio[]={"Unknown","Busy","Ready","Profile mismatch","Timeout","I/O error","Verify failed"};
  if(s_current_lvgl_page!=DISPLAY_HMI_PAGE_HIDDEN) { return; }
  s_content_pending = 0U;
  s_next_comm_ms = s_last_tick_ms + 200U;
  App_CopyLoraLab(&s_comm_state);
  if (s_comm_view == UI_COMM_LOCAL) {
    Px4Lite_ModuleStatus_t status;
    App_RemoteNodeView_t peer;
    const char *peer_state;
    Px4Lite_Result_t result = App_GetModuleStatus(PX4LITE_MODULE_LORA, &status);
    Px4Lite_Result_t peer_result = App_CopySelectedRemoteNodeStatus(&peer, s_last_tick_ms);
    const char *link_state = result == PX4LITE_OK ? UiModuleState(status.state) : "N/A";
    if (s_comm_state.radio.channel_known) {
      (void)UiFormat(s_page_info_text, sizeof(s_page_info_text), "Local LoRa / %s / Actual CH %u",
                     link_state, (unsigned int)s_comm_state.radio.channel);
    } else { (void)UiFormat(s_page_info_text, sizeof(s_page_info_text), "Local LoRa / %s / Actual CH N/A", link_state); }
    UiText(s_page_info, s_page_info_text);
    if (peer_result == PX4LITE_OK) {
      if (peer.id_conflict) { peer_state = "ID CONFLICT"; }
      else if (peer.state == APP_REMOTE_NODE_STALE) { peer_state = "STALE"; }
      else if (peer.state == APP_REMOTE_NODE_ACTIVE) { peer_state = "Receiving"; }
      else { peer_state = peer.identity_known ? "Discovered" : "ID unknown"; }
      (void)UiFormat(s_row_text[0], UI_ROW_TEXT_LEN, "RX node %u / %s / Frames %lu",
                     (unsigned int)peer.node_id, peer_state, (unsigned long)peer.rx_frame_count);
    } else { (void)UiFormat(s_row_text[0], UI_ROW_TEXT_LEN, "%s", "RX node / waiting"); }
    if (peer_result == PX4LITE_OK && peer.heartbeat_known && !peer.id_conflict) {
      (void)UiFormat(s_row_text[1], UI_ROW_TEXT_LEN, "Peer heartbeat %lu ms ago   Peer loss est. %.1f%%",
                     (unsigned long)Px4Lite_ElapsedMs(s_last_tick_ms, peer.last_heartbeat_ms), (double)peer.rx_loss_rate_x10 / 10.0);
    } else { (void)UiFormat(s_row_text[1], UI_ROW_TEXT_LEN, "Peer heartbeat N/A"); }
    (void)UiFormat(s_row_text[2], UI_ROW_TEXT_LEN, "Lab TX %s   RX CRC errors %lu   RX drops %lu",
                   s_comm_state.running ? "running" : "stopped", (unsigned long)s_comm_state.crc_errors, (unsigned long)s_comm_state.rx_drops);
    UiText(s_row_labels[0], s_row_text[0]);
    UiText(s_row_labels[1], s_row_text[1]);
    UiText(s_row_labels[2], s_row_text[2]);
    return;
  }
  if(s_comm_view==UI_COMM_EXPERIMENT) {
    (void)UiFormat(s_page_info_text,sizeof(s_page_info_text),"Experiment / %s / %s",s_comm_state.running?"RUNNING":"STOPPED",results[s_comm_state.result]);
    (void)UiFormat(s_row_text[2],UI_ROW_TEXT_LEN,"Queued(lab) %lu   UART(all) %lu   Module idle(all) %lu",(unsigned long)s_comm_state.queued_frames,(unsigned long)s_comm_state.radio.uart_done,(unsigned long)s_comm_state.radio.module_idle);
    (void)UiFormat(s_row_text[3],UI_ROW_TEXT_LEN,"RX(session) %lu   CRC %lu   Drop %lu   Loss est. %.1f%%",(unsigned long)s_comm_state.rx_frames,(unsigned long)s_comm_state.crc_errors,(unsigned long)s_comm_state.rx_drops,s_comm_state.loss_rate_x10/10.0);
    UiText(s_row_labels[2],s_row_text[2]); UiText(s_row_labels[3],s_row_text[3]);
  } else {
    (void)UiFormat(s_page_info_text,sizeof(s_page_info_text),"Config%s / Node: %s / LoRa: %s",
      (s_comm_state.radio.busy || s_comm_state.address.busy)?" Working":
      ((s_comm_state.result==PX4LITE_LAB_ERROR)?" Rejected":""),
      address[s_comm_state.address.result],radio[s_comm_state.radio.result]);
    (void)UiFormat(s_row_text[0],UI_ROW_TEXT_LEN,"Current Node %u   Saved %u   %s",(unsigned int)s_comm_state.address.current_node_id,(unsigned int)s_comm_state.address.saved_node_id,s_comm_state.address.reboot_pending?"Reboot required":"");
    (void)UiFormat(s_row_text[1],UI_ROW_TEXT_LEN,"Node ID: %u",(unsigned int)s_comm_node);
    UiText(s_row_labels[0],s_row_text[0]); UiText(s_row_labels[1],s_row_text[1]);
    UiCommRadioReadback(&s_comm_state.radio, radio);
  }
  if(s_comm_feedback_until_ms && (int32_t)(s_comm_feedback_until_ms-s_last_tick_ms)>0) {
    size_t used=strlen(s_page_info_text);
    (void)UiFormat(s_page_info_text+used,sizeof(s_page_info_text)-used," / Busy");
    UiMarkTextChanged(s_page_info_text);
  }
  UiText(s_page_info,s_page_info_text);
}

/** @brief 停用页用 N/A 占位并解除模块读数绑定，公共页头继续刷新。 */
static void UiSetClosedPlaceholders(void)
{
  uint16_t id;
  for (id = 0U; id < DISPLAY_HMI_VAR_COUNT; id++) {
    if (id == DISPLAY_HMI_VAR_VIEW_NODE_ID || id == DISPLAY_HMI_VAR_FLIGHT_TIME_S) { continue; }
    if (s_value_slots[id].label) {
      UiText(s_value_slots[id].label, "N/A");
      s_value_slots[id].label = NULL;
    }
  }
  lv_obj_set_style_text_font(s_page_info, &display_lvgl_font_zh_16, 0);
  UiText(s_page_info, s_current_lvgl_page == DISPLAY_HMI_PAGE_HIDDEN ?
         "\xE5\xB7\xB2\xE5\x85\xB3\xE9\x97\xAD" "   /   Actual CH N/A" :
         "\xE5\xB7\xB2\xE5\x85\xB3\xE9\x97\xAD"); /* 已关闭 */
}

/** @brief 重排唯一工作区，既不分配控件也不发控制命令。 */
static void Display_LvglLayout(void)
{
  uint8_t closed = UiExperimentPageClosed();
  if (s_layout_stage == 0U) { s_layout_stage = 1U; }
  if (s_layout_stage == 1U) {
  LvPortDisp_AbortHudFrame();
  /* 外部按键也可切页。先取消旧触点，防止同一池对象改绑后把松手识别为新动作。 */
  UiCancelActiveTouch();
  Display_LvglResetWorkspace();
    s_layout_stage = 2U; return;
  }
  if (s_layout_stage == 2U) {
  Display_LvglLayoutChrome();
    s_layout_stage = 3U; return;
  }
  if (s_layout_stage == 3U) {
  if (closed && !UiIsPrimaryExperimentPage()) { Display_LvglLayoutClosedModule(); }
  else switch (s_current_lvgl_page) {
    case DISPLAY_HMI_PAGE_SELF_CHECK: Display_LvglLayoutSelfCheck(); break;
    case DISPLAY_HMI_PAGE_FLIGHT: Display_LvglLayoutFlight(); break;
    case DISPLAY_HMI_PAGE_AIRCRAFT: Display_LvglLayoutAttitude(); break;
    case DISPLAY_HMI_PAGE_DATA: Display_LvglLayoutGnss(); break;
    case DISPLAY_HMI_PAGE_MOTOR: Display_LvglLayoutMotor(); break;
    case DISPLAY_HMI_PAGE_ALARM: Display_LvglLayoutAlarms(); break;
    case DISPLAY_HMI_PAGE_DIAGNOSTICS: Display_LvglLayoutDiagnostics(); break;
    case DISPLAY_HMI_PAGE_DETAILS: Display_LvglLayoutDetails(); break;
#if PX4LITE_ENABLE_LOCAL_CAPTURE
    case DISPLAY_HMI_PAGE_INSPECTOR: case DISPLAY_HMI_PAGE_NMEA: Display_LvglLayoutInspector(); break;
#endif
    case DISPLAY_HMI_PAGE_SERIAL: Display_LvglLayoutSerial(); break;
#if BUSINESS_ENABLE_LOCAL_OBSERVATION
    case DISPLAY_HMI_PAGE_OBSERVE: Display_LvglLayoutObservation(); break;
#endif
    case DISPLAY_HMI_PAGE_RECORD: Display_LvglLayoutRecording(); break;
    case DISPLAY_HMI_PAGE_HIDDEN: Display_LvglLayoutComm(); break;
    case DISPLAY_HMI_PAGE_BARO: Display_LvglLayoutExperimentModule(PX4LITE_MODULE_BARO); break;
    case DISPLAY_HMI_PAGE_REMOTE_ID: Display_LvglLayoutExperimentModule(PX4LITE_MODULE_REMOTE_ID); break;
    default: break;
  }
  if (closed && s_page_info) { UiSetClosedPlaceholders(); }
    s_layout_stage = 4U; return;
  }
  if (s_layout_stage == 4U) {
  if ((!closed || s_page_info) && s_current_lvgl_page != DISPLAY_HMI_PAGE_SELF_CHECK &&
      s_current_lvgl_page != DISPLAY_HMI_PAGE_ALARM && s_current_lvgl_page != DISPLAY_HMI_PAGE_DIAGNOSTICS) {
    Display_LvglLayoutSummary();
  }
    s_layout_stage = 5U; return;
  }
  Display_LvglUpdateAlarms();
  if (s_current_lvgl_page == DISPLAY_HMI_PAGE_DIAGNOSTICS) { Display_LvglUpdateModules(); }
  if (!closed) {
    if (UiHasExperimentReadings()) {
      Display_LvglUpdateExperimentModule(UiExperimentPageModule());
    } else {
      Display_LvglUpdateComm();
    }
  }
  s_layout_stage = 0U;
}

/** @brief 初始化硬件与静态工作区；显示恢复复用已有对象。 */
Display_Result_t Display_LvglInit(uint32_t now_ms)
{
  if (!s_lvgl_core_ready) { lv_init(); s_lvgl_core_ready = 1U; }
  if (!LvPortDisp_Init()) { s_lvgl_display_ready = 0U; return DISPLAY_ERROR; }
  (void)LvPortIndev_Init();
  s_last_tick_ms = now_ms;
  s_hud.ready=0U;s_hud_polled=0U;
  Display_LvglInitWorkspace();
  s_lvgl_display_ready = 1U;
  do { Display_LvglLayout(); } while (s_layout_stage != 0U);
  return DISPLAY_OK;
}

/** @brief 检查 LCD 后端状态；触摸状态独立经运行状态接口提供。 */
Display_Result_t Display_LvglSelfCheck(uint16_t *error_code)
{
  if (error_code) { *error_code = s_lvgl_display_ready ? 0U : 1U; }
  return s_lvgl_display_ready ? DISPLAY_OK : DISPLAY_NOT_READY;
}

/** @brief 请求所属显示任务重试硬件，不销毁工作区或清除事件。 */
void Display_LvglRequestRecover(void) { s_lvgl_display_ready = 0U; }

/** @brief 页面切换/重排的即时服务提示。 */
uint8_t Display_LvglNeedsRefresh(void)
{
  return (uint8_t)(s_lvgl_display_ready && (s_page_change_requested || s_layout_requested || s_content_pending));
}

/** @brief 服务触摸及预算化视图；HUD准备不暴露条带，整帧集中提交计入真实耗时。 */
Display_Result_t Display_LvglRefreshStep(uint32_t now_ms, uint32_t budget_us)
{
  uint32_t elapsed_ms;
  uint32_t started_us = App_RuntimeGetUs();
  uint32_t handler_started_us;
  uint32_t handler_us;
  App_RuntimeSnapshot_t runtime;
  App_ModuleExperimentDisplay_t experiment;
  uint8_t experiment_closed;
  if (!s_lvgl_display_ready) { return DISPLAY_NOT_READY; }
  LvPortDisp_BeginStep(started_us, budget_us);
  Display_Gt911_Service(now_ms);
  elapsed_ms = now_ms - s_last_tick_ms;
  s_last_tick_ms = now_ms;
  if (elapsed_ms) { lv_tick_inc(elapsed_ms); }
  App_CopyModuleExperimentDisplay(&experiment);
  UiApplyExperimentDisplay(&experiment);
  if (s_page_change_requested) {
    s_page_change_requested = 0U;
    if (s_requested_page != s_current_lvgl_page) { (void)Display_SetHmiPage(s_requested_page); }
  }
  experiment_closed = UiExperimentPageClosed();
  if (s_layout_requested) { s_layout_requested = 0U; s_layout_stage = 1U; }
  if (App_RuntimeGetUs() - started_us < budget_us) {
    if (s_layout_stage) {
      /* 各阶段只执行一次。软预算耗尽时保留阶段号，下次从该阶段继续。 */
      while (s_layout_stage && App_RuntimeGetUs() - started_us < budget_us) {
        Display_LvglLayout();
      }
    }
    else if (!experiment_closed && s_current_lvgl_page == DISPLAY_HMI_PAGE_HIDDEN && (s_content_pending || (int32_t)(now_ms-s_next_comm_ms)>=0)) { Display_LvglUpdateComm(); }
    else if (!experiment_closed && UiHasExperimentReadings() &&
             (int32_t)(now_ms - s_next_module_page_ms) >= 0) { Display_LvglUpdateExperimentModule(UiExperimentPageModule()); }
#if BUSINESS_ENABLE_LOCAL_OBSERVATION
    else if (s_current_lvgl_page == DISPLAY_HMI_PAGE_OBSERVE && (s_content_pending || (int32_t)(now_ms-s_observe_due_ms)>=0)) { Display_LvglUpdateObservation();s_observe_due_ms=now_ms+200U; }
#endif
    else if (s_current_lvgl_page == DISPLAY_HMI_PAGE_RECORD && (s_content_pending || (int32_t)(now_ms-s_secondary_due_ms)>=0)) { Display_LvglUpdateRecording();s_secondary_due_ms=now_ms+200U; }
    else if (s_current_lvgl_page == DISPLAY_HMI_PAGE_SERIAL && (s_content_pending || (int32_t)(now_ms-s_secondary_due_ms)>=0)) { Display_LvglUpdateSerial();s_secondary_due_ms=now_ms+200U; }
    else if (!experiment_closed && s_current_lvgl_page == DISPLAY_HMI_PAGE_DETAILS && (s_content_pending || (int32_t)(now_ms-s_details_due_ms) >= 0)) { Display_LvglUpdateDetails(); s_details_due_ms = now_ms+200U; }
#if PX4LITE_ENABLE_LOCAL_CAPTURE
    else if (!experiment_closed && (s_current_lvgl_page == DISPLAY_HMI_PAGE_INSPECTOR || s_current_lvgl_page == DISPLAY_HMI_PAGE_NMEA) && (s_content_pending || (int32_t)(now_ms-s_secondary_due_ms) >= 0)) { Display_LvglUpdateInspector(); s_secondary_due_ms=now_ms+(s_inspector_mode?200U:1000U); }
#endif
    else if ((int32_t)(now_ms - s_next_status_ms) >= 0) { Display_LvglUpdateModules(); s_next_status_ms = now_ms + 1000U; }
  }
  if (UiMotorInputPage()) {
    if (App_IsMotorPowerInhibited() != s_motor_power_inhibited) { UiMotorLockControls(); }
    UiText(s_freeze_label, s_motor_power_inhibited ? "Power inhibited" : s_control_feedback);
  } else if (s_current_lvgl_page == DISPLAY_HMI_PAGE_DETAILS) { UiText(s_freeze_label, s_control_feedback); }
  if (!s_layout_stage) {
    uint16_t scanned = UiValuesPending() ? 0U : DISPLAY_HMI_VAR_COUNT;
    while (scanned++ < DISPLAY_HMI_VAR_COUNT && App_RuntimeGetUs() - started_us < budget_us) {
      uint16_t id = s_value_cursor;
      s_value_cursor = (uint16_t)((s_value_cursor + 1U) % DISPLAY_HMI_VAR_COUNT);
      if (s_value_pending[id / 8U] & (1U << (id % 8U))) {
        s_value_pending[id / 8U] &= (uint8_t)~(1U << (id % 8U));
        Display_LvglApplyValue((Display_HmiVariableId_t)id);
      }
    }
  } else { LvPortDisp_BeginStep(started_us, 0U); }
  if (!experiment_closed && App_RuntimeGetUs()-started_us<budget_us) { Display_LvglHudService(now_ms); }
  handler_started_us = App_RuntimeGetUs();
  lv_timer_handler();
  if(LvPortDisp_FinishHudFrame()==2U) { s_hud.ready=0U; }
  handler_us = App_RuntimeGetUs() - handler_started_us;
  (void)App_CopyRuntimeStats(&runtime, now_ms);
  LvPortDisp_GetFlushTime(&runtime.display.flush_us, &runtime.display.flush_max_us);
  runtime.display.render_us = (handler_us >= runtime.display.flush_us) ? handler_us - runtime.display.flush_us : 0U;
  if (runtime.display.render_us > runtime.display.render_max_us) { runtime.display.render_max_us = runtime.display.render_us; }
  if (now_ms - s_lvgl_memory_ms >= 1000U) {
    lv_mem_monitor_t memory;
    lv_mem_monitor(&memory);
    runtime.display.lvgl_used = memory.total_size - memory.free_size;
    /* 当前量和采样峰值同用池大小减空闲，避免混用 LVGL 分配计数与池占用。 */
    if (runtime.display.lvgl_used > runtime.display.lvgl_peak) { runtime.display.lvgl_peak = runtime.display.lvgl_used; }
    runtime.display.lvgl_max_free = memory.free_biggest_size;
    runtime.display.lvgl_fragmentation = memory.frag_pct;
    s_lvgl_memory_ms = now_ms;
  }
  App_ReportDisplayRuntime(&runtime.display);
#if PX4LITE_ENABLE_LOCAL_CAPTURE
  if(s_capture_desired_source!=255U && (s_current_lvgl_page==DISPLAY_HMI_PAGE_INSPECTOR || s_current_lvgl_page==DISPLAY_HMI_PAGE_NMEA)) {
    App_CaptureStatus_t capture;(void)App_CopyCaptureStatus(&capture);
    if(!capture.pending) {
      if(capture.source==s_capture_desired_source) { s_capture_desired_source=255U; }
      else { UiCaptureRequest(PX4LITE_CAPTURE_SELECT,s_capture_desired_source,0U); }
    }
  }
  if(s_capture_pause_on_exit) {
    App_CaptureStatus_t capture;
    (void)App_CopyCaptureStatus(&capture);
    if(!capture.pending) {
      App_CaptureRequest_t request={PX4LITE_CAPTURE_PAUSE,0U,0U,0U};request.source=capture.source;request.filter=capture.filter;
      if(App_RequestCapture(&request)==PX4LITE_OK) { s_capture_pause_on_exit=0U; }
    }
  }
#endif
  return DISPLAY_OK;
}

/** @brief 写入常规HMI缓存并设置待更新位；圆圈独立取数，不新增控件。 */
Display_Result_t Display_LvglSetValue(Display_HmiVariableId_t id, uint32_t value)
{
  uint8_t changed;
  if (id >= DISPLAY_HMI_VAR_COUNT) { return DISPLAY_ERROR; }
  changed = (uint8_t)(!s_value_valid[id] || s_values[id] != value);
  s_values[id] = value; s_value_valid[id] = 1U;
  if (changed) {
    /* 状态可先于按钮重绘更新，旧手势必须在观察到变化时失效。 */
    if (id == DISPLAY_HMI_VAR_MOTOR_LOCKED) { s_motor_lock_touch_target = UI_MOTOR_LOCK_TOUCH_NONE; }
    s_value_pending[id / 8U] |= (uint8_t)(1U << (id % 8U));
  }
  return DISPLAY_OK;
}

/** @brief 只在可见文字改变时刷新标签，避免舍入后同值仍重画整个数值区。 */
static void Display_LvglUpdateValueLabel(Display_HmiVariableId_t id)
{
  Display_LvglValueSlot_t *slot = &s_value_slots[id];
  char text[DISPLAY_LVGL_VALUE_TEXT_LEN];
  if (!slot->label) { return; }
  Display_LvglFormatValue(id, s_values[id], text);
  if (strcmp(slot->text, text) != 0) {
    memcpy(slot->text, text, strlen(text) + 1U);
    UiTextForce(slot->label, slot->text);
  }
}

/** @brief 预算允许时应用一个缓存值，解析/快照复制阶段不操作LVGL。 */
static void Display_LvglApplyValue(Display_HmiVariableId_t id)
{
  uint32_t value = s_values[id];
  if (!s_workspace_ready) { return; }
  Display_LvglUpdateValueLabel(id);
  if (id == DISPLAY_HMI_VAR_MOTOR_LOCKED) { UiMotorLockControls(); }
  if ((id >= DISPLAY_HMI_VAR_MOTOR_TARGET_1) && (id <= DISPLAY_HMI_VAR_MOTOR_TARGET_4) && (s_current_lvgl_page == DISPLAY_HMI_PAGE_MOTOR)) {
    uint8_t index = (uint8_t)(id - DISPLAY_HMI_VAR_MOTOR_TARGET_1);
    if (!s_value_valid[id]) { lv_obj_add_flag(s_motor_pwm_bars[index], LV_OBJ_FLAG_HIDDEN); return; }
    lv_obj_clear_flag(s_motor_pwm_bars[index], LV_OBJ_FLAG_HIDDEN);
    if (!s_motor_slider_dragging[index] && !lv_slider_is_dragged(s_motor_pwm_bars[index])) {
      s_control_update_active = 1U; lv_slider_set_value(s_motor_pwm_bars[index], Display_LvglClampPercent(value), LV_ANIM_OFF); s_control_update_active = 0U;
    }
  }
  if ((id >= DISPLAY_HMI_VAR_ATTITUDE_ACTION) && (id <= DISPLAY_HMI_VAR_ATTITUDE_REFERENCE) &&
      (id != DISPLAY_HMI_VAR_ATTITUDE_PHASE)) {
    Display_LvglUpdateValueLabel(DISPLAY_HMI_VAR_ATTITUDE_PHASE);
  }
  if ((id == DISPLAY_HMI_VAR_ROLL) || (id == DISPLAY_HMI_VAR_PITCH) || (id == DISPLAY_HMI_VAR_YAW)) {
    /* 圆圈由独立快照驱动；200ms数字不能把绘制中帧退回旧角度或重新失效尾带。 */
    if(s_current_lvgl_page!=DISPLAY_HMI_PAGE_AIRCRAFT && s_current_lvgl_page!=DISPLAY_HMI_PAGE_OBSERVE) { lv_obj_add_flag(s_attitude_obj, LV_OBJ_FLAG_HIDDEN); }
  }
}

/** @brief 值无效时撤销旧值，不把未知数字变成有效零。 */
Display_Result_t Display_LvglInvalidateValue(Display_HmiVariableId_t id)
{
  if (id >= DISPLAY_HMI_VAR_COUNT) { return DISPLAY_ERROR; }
  if (s_value_valid[id] == 0U) { return DISPLAY_OK; }
  s_value_valid[id] = 0U;
  if (id == DISPLAY_HMI_VAR_MOTOR_LOCKED) { s_motor_lock_touch_target = UI_MOTOR_LOCK_TOUCH_NONE; }
  s_value_pending[id / 8U] |= (uint8_t)(1U << (id % 8U));
  if ((id >= DISPLAY_HMI_VAR_MOTOR_TARGET_1) && (id <= DISPLAY_HMI_VAR_MOTOR_TARGET_4)) {
    uint8_t index = (uint8_t)(id - DISPLAY_HMI_VAR_MOTOR_TARGET_1);
    s_motor_slider_dragging[index] = 0U; s_motor_touch_valid[index] = 0U;
  }
  return DISPLAY_OK;
}

/** @brief 显示 Control 最终输出脉宽，不用百分数推算或改变目标。 */
Display_Result_t Display_LvglSetMotorPulseUs(uint8_t motor_index, uint16_t pulse_us)
{
  if (motor_index >= 4U) { return DISPLAY_ERROR; }
  if ((pulse_us < PX4LITE_CONTROL_ESC_MIN_PULSE_US) || (pulse_us > PX4LITE_CONTROL_ESC_MAX_PULSE_US)) {
    (void)Display_LvglInvalidateMotorPulseUs(motor_index);
    return DISPLAY_ERROR;
  }
  if (s_motor_pulse_valid[motor_index] && s_motor_pulse_us[motor_index] == pulse_us) { return DISPLAY_OK; }
  s_motor_pulse_us[motor_index] = pulse_us; s_motor_pulse_valid[motor_index] = 1U;
  (void)UiFormat(s_motor_pulse_text[motor_index], sizeof(s_motor_pulse_text[motor_index]), "%uus", (unsigned int)pulse_us);
  UiText(s_motor_pulse_labels[motor_index], s_motor_pulse_text[motor_index]);
  return DISPLAY_OK;
}

/** @brief 撤销一路实际脉宽；无效时不显示旧值或 ESC 最小输出假值。 */
Display_Result_t Display_LvglInvalidateMotorPulseUs(uint8_t motor_index)
{
  if (motor_index >= 4U) { return DISPLAY_ERROR; }
  s_motor_pulse_valid[motor_index] = 0U;
  (void)UiFormat(s_motor_pulse_text[motor_index], sizeof(s_motor_pulse_text[motor_index]), "N/A");
  UiText(s_motor_pulse_labels[motor_index], s_motor_pulse_text[motor_index]);
  return DISPLAY_OK;
}

/** @brief 切换两层导航；主入口始终使用本机数据。 */
Display_Result_t Display_LvglSetPage(Display_HmiPage_t page)
{
  if (!s_lvgl_display_ready) { return DISPLAY_NOT_READY; }
  if (page == DISPLAY_HMI_PAGE_LOGO) { page = DISPLAY_HMI_PAGE_SELF_CHECK; }
  if (page >= DISPLAY_HMI_PAGE_COUNT || page == DISPLAY_HMI_PAGE_EVENT_HISTORY) { return DISPLAY_ERROR; }
#if !BUSINESS_ENABLE_LOCAL_OBSERVATION
  if (page == DISPLAY_HMI_PAGE_OBSERVE) { return DISPLAY_ERROR; }
#endif
#if PX4LITE_ENABLE_LOCAL_CAPTURE
  if((s_current_lvgl_page==DISPLAY_HMI_PAGE_INSPECTOR || s_current_lvgl_page==DISPLAY_HMI_PAGE_NMEA) && page!=s_current_lvgl_page) { s_capture_pause_on_exit=1U; }
  if(page==DISPLAY_HMI_PAGE_INSPECTOR || page==DISPLAY_HMI_PAGE_NMEA) {
    App_CaptureStatus_t status;(void)App_CopyCaptureStatus(&status);s_capture_pause_on_exit=0U;s_inspector_mode=0U;
    if(page==DISPLAY_HMI_PAGE_NMEA) { s_capture_desired_source=PX4LITE_CAPTURE_NMEA; }
    else if(s_capture_desired_source==255U) { s_capture_desired_source=status.source==PX4LITE_CAPTURE_NMEA?PX4LITE_CAPTURE_LORA_RX:status.source; }
  }else { s_capture_desired_source=255U; }
#else
  if (page == DISPLAY_HMI_PAGE_INSPECTOR || page == DISPLAY_HMI_PAGE_NMEA) { return DISPLAY_ERROR; }
#endif
  if (page <= DISPLAY_HMI_PAGE_ALARM) { s_primary_page = page; }
  if (page == DISPLAY_HMI_PAGE_DETAILS) {
    s_details_kind = s_primary_page == DISPLAY_HMI_PAGE_FLIGHT ? UI_DETAILS_POWER :
      (s_primary_page == DISPLAY_HMI_PAGE_DATA ? UI_DETAILS_GNSS :
       (s_primary_page == DISPLAY_HMI_PAGE_MOTOR ? UI_DETAILS_MOTOR : UI_DETAILS_IMU));
  }
  s_current_lvgl_page = page;
  s_motor_lock_touch_target = UI_MOTOR_LOCK_TOUCH_NONE;
  LvPortDisp_AbortHudFrame();
  s_hud.ready=0U;s_hud_polled=0U;
  s_layout_requested = 1U;
  return DISPLAY_OK;
}

/** @brief 同一快照同时更新列表与详情；严重度和触发时刻变化也会刷新，不在 UI 重读告警。 */
void Display_LvglSetAlarmSnapshot(const App_AlarmSnapshot_t *alarm, const uint32_t *packed, uint16_t count)
{
  uint16_t i;
  uint8_t changed;
  uint8_t available = (alarm != 0) ? 1U : 0U;
  if (count > UI_ALARM_CAP) { count = UI_ALARM_CAP; }
  if (!packed || !available) { count = 0U; }
  changed = (uint8_t)((s_alarm_count != count) || (s_alarm_available != available));
  if (available) {
    for (i = 0U; i < PX4LITE_MODULE_COUNT; ++i) {
      const App_AlarmRecord_t *old_record = &s_alarm_details.records[i];
      const App_AlarmRecord_t *new_record = &alarm->records[i];
      if ((old_record->active != new_record->active) || (old_record->source_id != new_record->source_id) ||
          (old_record->fault_code != new_record->fault_code) || (old_record->severity != new_record->severity) ||
          (old_record->raised_ms != new_record->raised_ms)) { changed = 1U; }
    }
    s_alarm_details = *alarm;
  }
  for (i = 0U; i < UI_ALARM_CAP; i++) {
    uint32_t value = (i < count) ? packed[i] : 0U;
    if (s_alarm_packed[i] != value) { s_alarm_packed[i] = value; changed = 1U; }
  }
  s_alarm_count = count;
  s_alarm_available = available;
  if (changed && s_workspace_ready) { Display_LvglUpdateAlarms(); }
}

/** @brief 冻结仅适用于观察数据；Display 门面保持控制/告警/时间实时。 */
uint8_t Display_LvglObservationFrozen(void) { return s_observation_frozen; }

/** @brief 只复制同一显示任务维护的 LCD/触摸状态，无硬件 I/O。 */
void Display_LvglGetStatus(Display_RuntimeStatus_t *out)
{
  Display_Gt911Status_t touch;
  if (!out) { return; }
  Display_Gt911_GetStatus(&touch);
  memset(out, 0, sizeof(*out));
  out->display_ready = s_lvgl_display_ready;
  out->touch_registered = LvPortIndev_IsRegistered();
  out->touch_ready = (uint8_t)(touch.ready && out->touch_registered);
  out->touch_recovering = touch.recovering;
  out->touch_last_error = touch.last_error;
  out->touch_recovery_count = touch.recovery_count;
}
