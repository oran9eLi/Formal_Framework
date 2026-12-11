/**
 * @file display_lvgl.c
 * @brief Display 层固定容量 LVGL 工作区、两层本机导航及活动告警视图。
 * @details 数据经display门面及App只读接口输入；圆圈沿用app_display_model的显示参考，
 * 不读取BSP、驱动私有数据或topic，不改变采集、估计及其他页面节拍。
 * 启动一次性创建控件和样式。切页只复用平铺控件，禁止清屏销毁/重建和隐式控制操作。
 */
#include "display_lvgl.h"
#include "lora_tx_power.h"
#include "business_template_config.h"
#if BUSINESS_ENABLE_LOCAL_OBSERVATION
#include "display_observation.h"
#endif
#include "display_hud_present.h"
#include "display_hud_masks.h"
#include "app_data_api.h"
#include "app_attitude_sim.h"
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
/** @brief 圆圈最多请求 25 Hz。沿用 2 ms 软预算，在途帧完成前不积压新帧。 */
#define DISPLAY_LVGL_HUD_PERIOD_MS 40U
#define UI_ESC_FRAME_PERIOD_MS   20U /**< 对齐显示任务节拍，合并连续触点。 */
#define UI_ESC_THUMB_HALF_W 8       /**< 滑块左右半宽，包含失效矩形预留。 */
#define UI_ESC_TRACK_INSET 15      /**< 滑块中心的端点留边，避开轨道圆角。 */
#define UI_ESC_TRACK_RADIUS 10
#define UI_ESC_THUMB_TOP 4
#define UI_ESC_THUMB_BOTTOM 29
#define UI_ESC_PROGRESS_TOP 33
#define UI_ESC_PROGRESS_BOTTOM 37
#define UI_ESC_TRACK_X 26U
#define UI_ESC_TRACK_Y 237U
#define UI_ESC_TRACK_WIDTH 650U
#define UI_ESC_TRACK_HEIGHT 42U
#define UI_OPERATION_PANEL_HEIGHT 362  /**< 操作区止于 y=424，底部导航从 y=430 开始。 */
#define UI_OPERATION_ACTION_Y 365     /**< 操作区末排按钮的统一起始位置。 */
#define UI_OPERATION_ACTION_HEIGHT 46 /**< 触摸高度，避免与底部导航重叠。 */
#define UI_IMU_ROW_TOP 109
#define UI_IMU_ROW_STEP 30
#define DISPLAY_LVGL_VALUE_TEXT_LEN 32U
#define UI_LABEL_COUNT 48U
#define UI_BUTTON_COUNT 16U
#define UI_NAV_COUNT ((uint8_t)(DISPLAY_HMI_PAGE_ALARM - DISPLAY_HMI_PAGE_SELF_CHECK + 1U))
#define UI_STATUS_COUNT 12U
#define UI_GNSS_STATUS_PERIOD_MS 50U  /**< 自检页仅轮询 GNSS 状态，单位 ms。 */
#define UI_STATUS_PERIOD_MS 250U      /**< 其余自检项读取间隔，状态不变时不重绘，单位 ms。 */
#define UI_DIAGNOSTICS_PERIOD_MS 1000U /**< 诊断页资源统计间隔，单位 ms。 */
#define UI_ALARM_CAP 16U
#define UI_TEXT_SLOT_COUNT (UI_LABEL_COUNT + UI_BUTTON_COUNT)
#define UI_TEXT_ROWS 8U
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
  UI_ACTION_MODULE_OPEN, UI_ACTION_RADIO_VIEW, UI_ACTION_RADIO_SETTING, UI_ACTION_RADIO_COMMAND,
  UI_ACTION_IMU_VIEW, UI_ACTION_IMU_TOOL, UI_ACTION_MOTOR_HOLD, UI_ACTION_ATTITUDE_SIM,
  UI_ACTION_ESC_CAL
} UiAction_t;
/** @brief 固定按钮描述；参数仅由显示任务修改。 */
typedef struct {
  lv_obj_t *obj; /**< 点击对象。 */
  lv_obj_t *label; /**< 静态按钮标题。 */
  UiAction_t action; /**< 当前页面动作。 */
  uint16_t argument; /**< 页面、动作或节点编号。 */
} UiButton_t;

static uint8_t s_esc_cal_percent; /**< 校准页临时滑条位置，不联动普通油门。 */
static uint8_t s_esc_cal_touched; /**< 最近已确认按在校准滑条上的手势。 */
static uint8_t s_esc_cal_start_percent; /**< 手势取消时恢复的上一次选择。 */
static uint8_t s_esc_cal_draw_percent; /**< 当前提交给显示的固定位置，独立于手势采样。 */
static uint32_t s_esc_cal_frame_due_ms;
static uint8_t s_esc_cal_preview_pending;
static lv_obj_t *s_esc_cal_preview_label;
static lv_obj_t *s_esc_cal_track;
static char s_esc_cal_preview_text[16];
static Px4Lite_EscCalPhase_t s_esc_cal_page_phase;
static Px4Lite_Result_t s_esc_cal_request;
static void UiEscCalAction(Px4Lite_EscCalAction_t action);

/** @brief 仿真设置与运行结果分离，换选项后仍能查看上次结果。 */
static App_AttitudeSimConfig_t s_sim_config = {APP_SIM_PD, APP_SIM_CALM, 30U, 0};
static const char *const s_sim_controllers[] = {"P", "PD", "PID"};
static const char *const s_sim_disturbances[] = {"None", "Pulse", "Steady"};
static const uint8_t s_sim_limits[] = {3U, 8U, 15U, 30U, 60U};
static const int8_t s_sim_biases[] = {0, 1, 3, 5, -5, -3, -1};
static char s_sim_option_text[4][32];
static App_SimStatus_t s_sim_rendered_status;
static App_MotorSnapshot_t s_motor_hold;
static uint8_t s_motor_held;
enum { UI_SIM_CONTROLLER, UI_SIM_DISTURBANCE, UI_SIM_LIMIT, UI_SIM_BIAS, UI_SIM_START, UI_SIM_RESET };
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
static lv_obj_t *s_panels[2];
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
static uint8_t s_comm_tx_blocked; /**< 仅用于实验页按钮外观，发射前由会话和驱动独立复核。 */
static const uint32_t s_comm_intervals[4]={1000U,2000U,5000U,10000U};
static const uint8_t s_comm_channels[]={PX4LITE_LAB_CHANNELS};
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
static uint32_t s_next_gnss_status_ms; /**< 自检页 GNSS 状态的下一次读取时刻，单位 ms。 */

/** @brief 通信页的本机统计入口和总视图数。 */
enum { UI_COMM_EXPERIMENT, UI_COMM_CONFIG, UI_COMM_LOCAL, UI_COMM_VIEW_COUNT };

/** @brief 专项页复用通信工作区；只在明确点击命令时申请改变无线模式。 */
enum { UI_RADIO_CLOSED, UI_RADIO_RUN, UI_RADIO_SETUP };
enum { UI_RADIO_TARGET, UI_RADIO_PROFILE, UI_RADIO_LENGTH, UI_RADIO_INTERVAL, UI_RADIO_COUNT };
static uint8_t s_radio_view, s_radio_target, s_radio_profile;
static uint8_t s_radio_length = 2U, s_radio_interval = 1U, s_radio_count = 2U;
static const uint16_t s_radio_targets[] = {1U, 2U, 0xFFFFU};
static const char * const s_radio_names[] = {"A (1)", "B (2)", "Broadcast FFFF"};
#if LORA_RADIO_T12S
static const char * const s_radio_profiles[] = {"T12S"};
static const uint16_t s_radio_lengths[] = {32U, 64U, 96U};
#else
static const char * const s_radio_profiles[] = {"Baseline", "LBT", "Air 4.8", "Packet 64"};
static const uint16_t s_radio_lengths[] = {32U, 64U, 96U, 128U};
#endif
static const struct {
  uint16_t frames;
  const char *label;
} s_radio_counts[] = {{10U,"10"}, {50U,"50"}, {100U,"100"}, {0U,"Continuous"}};
static uint16_t s_radio_disabled; /**< 工作区中本次已禁用的按钮位图，布局时清零。 */
static Px4Lite_Result_t s_radio_feedback;
static uint32_t s_radio_feedback_until_ms;

/** @brief 详情页按此顺序轮换数据组，返回入口仍由主页面决定。 */
enum { UI_DETAILS_IMU, UI_DETAILS_GNSS, UI_DETAILS_POWER, UI_DETAILS_MOTOR, UI_DETAILS_COUNT };

/** @brief IMU 详情内切换通用工具；切页只改变视图，不中止后台测量。 */
enum {
  UI_IMU_CLOSED, UI_IMU_DATA, UI_IMU_ANGLES, UI_IMU_STATS,
  UI_IMU_RECORDS, UI_IMU_SETUP, UI_IMU_REVIEW, UI_IMU_REVIEW_ANGLES, UI_IMU_CONFIRM
};
/** @brief 仅显示侧的字段、时长、延时草稿；其余按钮直接使用教学命令编号。 */
enum {
  UI_IMU_GROUP = 16, UI_IMU_TIME, UI_IMU_DELAY, UI_IMU_DEFAULT,
  UI_IMU_FIELD, UI_IMU_PREV_PAGE, UI_IMU_NEXT_PAGE, UI_IMU_SELECT, UI_IMU_SAVE_ONE,
  UI_IMU_REC_DELAY, UI_IMU_INTERVAL, UI_IMU_SAMPLES, UI_IMU_PREV, UI_IMU_NEXT
};
enum { UI_RECORD_ROWS = 5, UI_RECORD_TEXT = 44, UI_RECORD_CELL = 28 };
static const uint8_t s_record_intervals[] = {1U, 2U, 5U, 10U, 15U, 30U, 60U};
static const char * const s_record_gap_labels[] = {
  "Every 1s", "Every 2s", "Every 5s", "Every 10s", "Every 15s", "Every 30s", "Every 60s"
};
static const char * const s_record_count_labels[] = {
  "Count 1", "Count 2", "Count 3", "Count 4", "Count 5",
  "Count 6", "Count 7", "Count 8", "Count 9", "Count 10"
};
static uint8_t s_record_field, s_record_selected, s_record_first_cell; /**< 表格字段、零基行号、复用标签首槽。 */
static uint8_t s_record_delay, s_record_interval, s_record_samples = 1U; /**< 记录计划独立于统计与保持。 */
static uint8_t s_record_rendered; /**< 已展示记录数；255 表示切页、选行或切字段后待重绘。 */
static uint16_t s_imu_disabled; /**< 复用按钮禁用位；只在状态变化时重绘。 */
static const uint8_t s_imu_delays[] = {0U, 3U, 5U, 10U};
static const uint8_t s_imu_times[] = {0U, 5U, 10U, 30U, 60U, 180U};
static const char * const s_imu_delay_text[] = {"Delay 0s", "Delay 3s", "Delay 5s", "Delay 10s"};
static const char * const s_imu_time_text[] = {"Manual", "Time 5s", "Time 10s", "Time 30s", "Time 60s", "Time 180s"};
static uint8_t s_imu_view;
static uint8_t s_bias_disabled; /**< 姿态主页 BIAS 禁用状态，页面重建时从按钮默认状态开始。 */
static uint8_t s_imu_delay_index, s_imu_time_index = 2U, s_imu_group;
static uint8_t s_imu_notice;
static uint32_t s_imu_notice_until_ms;
static Px4Lite_ImuLabView_t s_imu_lab; /**< 显示任务独占一组快照，锁存和统计使用不同的时基。 */
static void UiImuClick(const UiButton_t *button);
static void UiImuLayout(void);
static void UiImuRefresh(void);
static uint8_t UiImuParent(void);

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

/** @brief 文本缓冲可能被多个可见对象共享，每个绑定都要独立重算。 */
static void UiMarkBoundText(lv_obj_t *obj, uint16_t slot, const char *text)
{
  if (obj && lv_label_get_text(obj) == text) {
    s_text_pending[slot / 8U] |= (uint8_t)(1U << (slot % 8U));
  }
}

/** @brief 在覆盖静态文本前检查当前页绑定；布局重建时会重新标记所有槽。 */
static void UiMarkTextChanged(const char *text)
{
  uint16_t i;
  for (i = 0U; i < s_label_used; i++) { UiMarkBoundText(s_labels[i], i, text); }
  for (i = 0U; i < s_button_used; i++) { UiMarkBoundText(s_buttons[i].label, UI_LABEL_COUNT + i, text); }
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
static void UiRefreshSelfCheck(uint32_t now_ms);
static void Display_LvglUpdateComm(void);
/** @brief UI 请求只提交应用队列，不直接操作 UART 或 Flash。 */
static void UiLabRequest(Px4Lite_LabOperation_t operation)
{
  Px4Lite_LabRequest_t request;
  if ((operation == PX4LITE_LAB_SEND || operation == PX4LITE_LAB_START) &&
      (s_comm_state.test.mode != PX4LITE_LAB_MODE_NORMAL ||
       !Lora_TxPowerAllowed(s_comm_state.radio.channel_known, s_comm_state.radio.tx_power_dbm))) {
    s_content_pending = 1U;
    return;
  }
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

/** @brief 模式名称由发布值确定，历史帧用采样时自己的值。 */
static const char *UiBiasName(uint8_t mode)
{
  return mode == PX4LITE_BIAS_AUTO ? "AUTO" : (mode == PX4LITE_BIAS_OFF ? "OFF" :
         (mode == PX4LITE_BIAS_MANUAL ? "MANUAL" : "N/A"));
}

/** @brief 校准进行中及尚未处理的切换，禁止再请求改变偏置。 */
static uint8_t UiBiasCalibrating(const App_AttitudeStatus_t *st)
{
  return (uint8_t)(st->auto_calibrating || (st->phase == PX4LITE_ATTITUDE_REQUESTED &&
                   (st->action == PX4LITE_ATTITUDE_ACTION_BIAS || st->action == PX4LITE_ATTITUDE_ACTION_MODE)) ||
                   st->phase == PX4LITE_ATTITUDE_WAIT_STILL || st->phase == PX4LITE_ATTITUDE_COLLECTING);
}

/** @brief 校准和模式切换由 Framework 再次核对；此处只控制触摸可用性。 */
static uint8_t UiBiasBlocked(const App_AttitudeStatus_t *st, uint8_t change_mode)
{
  return (uint8_t)(!st->measurement_valid || st->bias_locked || st->phase == PX4LITE_ATTITUDE_REQUESTED ||
                   UiBiasCalibrating(st) || (!change_mode && st->bias_mode == PX4LITE_BIAS_OFF));
}

/** @brief 仅在本机操作入口重查已发布状态。ZERO 和 RESTORE 沿用原请求语义。 */
static void UiAttitudeClick(Px4Lite_AttitudeAction_t action)
{
  if (action == PX4LITE_ATTITUDE_ACTION_BIAS || action == PX4LITE_ATTITUDE_ACTION_MODE) {
    App_AttitudeStatus_t st;
    uint8_t change = (uint8_t)(action == PX4LITE_ATTITUDE_ACTION_MODE);
    if (s_layout_stage || s_layout_requested || s_page_change_requested || UiExperimentPageClosed() ||
        (change ? (s_current_lvgl_page != DISPLAY_HMI_PAGE_DETAILS || s_imu_view != UI_IMU_DATA) :
                  (s_current_lvgl_page != DISPLAY_HMI_PAGE_AIRCRAFT))) { return; }
    if (App_CopyAttitudeStatus(&st) != PX4LITE_OK || UiBiasBlocked(&st, change)) {
      UiControlFeedback(DISPLAY_NOT_READY);
      return;
    }
  }
  UiControlFeedback(Display_RequestAttitudeAction(action));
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
    } else if (action == PX4LITE_ATTITUDE_ACTION_MODE) {
      (void)snprintf(text, DISPLAY_LVGL_VALUE_TEXT_LEN, "Bias mode changed");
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

    /* 仅提交与本条带相交的梯线，包含短划线缺口、取整和抗锯齿边缘。 */
    if (dc->clip_area && (my + 22.0f < dc->clip_area->y1 || my - 22.0f > dc->clip_area->y2)) { continue; }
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

      /* 刻度最长 9 px。被剔除时仍推进方向，保持原有角度序列。 */
      pa.y = (lv_coord_t)((float)cy + (dyy * (float)r_co));
      if (dc->clip_area && (pa.y + 13 < dc->clip_area->y1 || pa.y - 13 > dc->clip_area->y2)) {
        Display_LvglHudNextTick(&dxx,&dyy);
        continue;
      }
      tdsc.width = ((d % 90) == 0) ? 2 : 1;
      pa.x = (lv_coord_t)((float)cx + (dxx * (float)r_co));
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

      if (dc->clip_area && (ly + 12 < dc->clip_area->y1 || ly - 12 > dc->clip_area->y2)) { continue; }
      txtdsc.color = (card_deg[c] == 0) ? lv_color_hex(attitude_valid ? 0xF2C14E : 0x909090) : lv_color_hex(attitude_valid ? 0xDCE8F2 : 0x808080);
      la.x1 = (lv_coord_t)(lx - 8);
      la.y1 = (lv_coord_t)(ly - 9);
      la.x2 = (lv_coord_t)(lx + 8);
      la.y2 = (lv_coord_t)(ly + 9);
      lv_draw_label(dc, &txtdsc, &la, card_txt[c], NULL);
    }
  }

  /* 顶部固定航向指针：指向罗盘当前航向位（航向朝上） */
  if (!dc->clip_area || (cy - r_ci + 5 >= dc->clip_area->y1 && cy - r_co - 2 <= dc->clip_area->y2)) {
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
  if (!dc->clip_area || (cy + 13 >= dc->clip_area->y1 && cy - 5 <= dc->clip_area->y2)) {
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

/** @brief 只在有数值待更新时检查绘制预算；超时的字段留到下次优先处理。 */
static void UiApplyPendingValues(uint32_t started_us, uint32_t budget_us)
{
  uint16_t first = s_value_cursor;
  if (!UiValuesPending()) { return; }
  do {
    uint16_t id = s_value_cursor;
    uint8_t mask = (uint8_t)(1U << (id % 8U));
    if (s_value_pending[id / 8U] & mask) {
      if (App_RuntimeGetUs() - started_us >= budget_us) { return; }
      s_value_pending[id / 8U] &= (uint8_t)~mask;
      Display_LvglApplyValue((Display_HmiVariableId_t)id);
    }
    s_value_cursor++;
    if (s_value_cursor == DISPLAY_HMI_VAR_COUNT) { s_value_cursor = 0U; }
  } while (s_value_cursor != first);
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

/** @brief 设置键独立循环，运行开始后本轮设置锁定。 */
static void UiAttitudeSimClick(const UiButton_t *button)
{
  unsigned int i;
  if (button->argument == UI_SIM_RESET) { App_ResetAttitudeSim(); }
  else if (App_AttitudeSimResult()->status != APP_SIM_RUNNING) {
    switch (button->argument) {
      case UI_SIM_CONTROLLER:
        s_sim_config.controller = (App_SimController_t)((s_sim_config.controller + 1U) % APP_SIM_CONTROLLER_COUNT);
        break;
      case UI_SIM_DISTURBANCE:
        s_sim_config.disturbance = (App_SimDisturbance_t)((s_sim_config.disturbance + 1U) % APP_SIM_DISTURBANCE_COUNT);
        break;
      case UI_SIM_LIMIT:
        for (i = 0U; i < sizeof(s_sim_limits) / sizeof(s_sim_limits[0]); i++) {
          if (s_sim_config.limit_percent == s_sim_limits[i]) {
            s_sim_config.limit_percent = s_sim_limits[(i+1U) % (sizeof(s_sim_limits) / sizeof(s_sim_limits[0]))];
            break;
          }
        }
        break;
      case UI_SIM_BIAS:
        for (i = 0U; i < sizeof(s_sim_biases) / sizeof(s_sim_biases[0]); i++) {
          if (s_sim_config.bias_deg == s_sim_biases[i]) {
            s_sim_config.bias_deg = s_sim_biases[(i+1U) % (sizeof(s_sim_biases) / sizeof(s_sim_biases[0]))];
            break;
          }
        }
        break;
      case UI_SIM_START: (void)App_StartAttitudeSim(&s_sim_config); break;
      default: break;
    }
  }
  s_content_pending = 1U;
}

/** @brief 只锁存显示用的同帧快照，不发出油门或模式命令。 */
static void UiMotorHoldClick(const UiButton_t *button)
{
  if (s_motor_held != 0U) { s_motor_held = 0U; }
  else if (App_CopyMotor(&s_motor_hold, s_last_tick_ms) == PX4LITE_OK) { s_motor_held = 1U; }
  UiText(button->label, s_motor_held != 0U ? "Live" : "Hold");
  s_content_pending = 1U;
}

/** @brief 滑块在有留边的轨道内移动，保持两端完整可见。 */
static lv_coord_t UiEscCalThumbX(const lv_area_t *area, uint8_t percent)
{
  return (lv_coord_t)(area->x1 + UI_ESC_TRACK_INSET +
    ((area->x2 - area->x1 - 2 * UI_ESC_TRACK_INSET) * percent + 50) / 100);
}

/** @brief 分别重画两个滑块位置和细进度线，沿途的厚底轨保留。 */
static void UiEscCalPresent(uint32_t now_ms)
{
  lv_area_t area, dirty;
  lv_coord_t old_x, new_x;
  if (s_esc_cal_draw_percent == s_esc_cal_percent || (int32_t)(now_ms-s_esc_cal_frame_due_ms) < 0 ||
      LvPortDisp_EscTrackPending()) { return; }
  lv_obj_get_coords(s_esc_cal_track, &area);
  old_x = UiEscCalThumbX(&area, s_esc_cal_draw_percent);
  new_x = UiEscCalThumbX(&area, s_esc_cal_percent);
  s_esc_cal_draw_percent = s_esc_cal_percent;
  s_esc_cal_frame_due_ms = now_ms + UI_ESC_FRAME_PERIOD_MS;
  dirty.x1 = (lv_coord_t)(old_x-UI_ESC_THUMB_HALF_W);
  dirty.x2 = (lv_coord_t)(old_x+UI_ESC_THUMB_HALF_W);
  dirty.y1 = (lv_coord_t)(area.y1+UI_ESC_THUMB_TOP);
  dirty.y2 = (lv_coord_t)(area.y1+UI_ESC_THUMB_BOTTOM);
  lv_obj_invalidate_area(s_esc_cal_track, &dirty);
  dirty.x1 = (lv_coord_t)(new_x-UI_ESC_THUMB_HALF_W);
  dirty.x2 = (lv_coord_t)(new_x+UI_ESC_THUMB_HALF_W);
  lv_obj_invalidate_area(s_esc_cal_track, &dirty);
  dirty.x1 = LV_MIN(old_x,new_x);
  dirty.x2 = LV_MAX(old_x,new_x);
  dirty.y1 = (lv_coord_t)(area.y1+UI_ESC_PROGRESS_TOP);
  dirty.y2 = (lv_coord_t)(area.y1+UI_ESC_PROGRESS_BOTTOM);
  lv_obj_invalidate_area(s_esc_cal_track, &dirty);
  s_esc_cal_preview_pending = 1U;
}

/** @brief 拖动时只刷新滑块和窄幅数字；松手后才重新核对校准按钮。 */
static void UiEscCalTouch(lv_event_code_t code, uint8_t percent)
{
  if (code == LV_EVENT_PRESSED) {
    s_esc_cal_start_percent = s_esc_cal_percent;
    s_esc_cal_touched = 1U;
  }
  if (!s_esc_cal_touched) { return; }
  s_esc_cal_percent = (code == LV_EVENT_PRESS_LOST) ? s_esc_cal_start_percent : percent;
  if (code == LV_EVENT_RELEASED || code == LV_EVENT_PRESS_LOST) {
    s_esc_cal_touched = 0U;
    s_esc_cal_frame_due_ms = s_last_tick_ms;
    s_content_pending = 1U;
    if (code == LV_EVENT_RELEASED && s_esc_cal_page_phase == PX4LITE_ESC_CAL_HIGH && percent == 0U) {
      UiEscCalAction(PX4LITE_ESC_LOW);
    }
  }
}

/** @brief 满高圆角底轨、细进度线和滑块使用同一帧的位置。 */
static void UiEscCalDraw(lv_event_t *event)
{
  lv_area_t area, bar, thumb;
  lv_draw_rect_dsc_t rect;
  lv_coord_t x;
  lv_draw_ctx_t *draw = lv_event_get_draw_ctx(event);
  lv_obj_get_coords(s_esc_cal_track, &area);
  x = UiEscCalThumbX(&area, s_esc_cal_draw_percent);
  lv_draw_rect_dsc_init(&rect);
  rect.bg_color = lv_color_hex(0x1F537D);
  if (!draw->clip_area || draw->clip_area->x1 < area.x1+UI_ESC_TRACK_RADIUS ||
      draw->clip_area->x2 > area.x2-UI_ESC_TRACK_RADIUS) { rect.radius = UI_ESC_TRACK_RADIUS; }
  lv_draw_rect(draw, &rect, &area);
  rect.radius = 0;
  bar.x1 = UiEscCalThumbX(&area, 0U);
  bar.x2 = UiEscCalThumbX(&area, 100U);
  bar.y1 = (lv_coord_t)(area.y1+UI_ESC_PROGRESS_TOP);
  bar.y2 = (lv_coord_t)(area.y1+UI_ESC_PROGRESS_BOTTOM);
  rect.bg_color = lv_color_hex(0x162F4A);
  lv_draw_rect(draw, &rect, &bar);
  bar.x2 = x;
  if (bar.x2 > bar.x1) {
    rect.bg_color = lv_color_hex(UI_COLOR_ACCENT);
    lv_draw_rect(draw, &rect, &bar);
  }
  thumb.x1 = (lv_coord_t)(x-UI_ESC_THUMB_HALF_W+1);
  thumb.x2 = (lv_coord_t)(x+UI_ESC_THUMB_HALF_W-1);
  thumb.y1 = (lv_coord_t)(area.y1+UI_ESC_THUMB_TOP);
  thumb.y2 = (lv_coord_t)(area.y1+UI_ESC_THUMB_BOTTOM);
  rect.radius = 5;
  rect.bg_color = lv_color_hex(lv_obj_has_state(s_esc_cal_track, LV_STATE_DISABLED) ? 0x8BA0B4 : 0xFFFFFF);
  lv_draw_rect(draw, &rect, &thumb);
}

/** @brief 手势只记录最新位置，释放和取消逻辑不等待绘图。 */
static void UiEscCalSliderEvent(lv_event_t *event)
{
  lv_event_code_t code = lv_event_get_code(event);
  lv_indev_t *indev;
  lv_point_t touch;
  lv_area_t track;
  int32_t left, width, offset;
  if (s_current_lvgl_page != DISPLAY_HMI_PAGE_ESC_CAL) { return; }
  if (code == LV_EVENT_DRAW_MAIN) { UiEscCalDraw(event); return; }
  if (code != LV_EVENT_PRESSED && code != LV_EVENT_PRESSING && code != LV_EVENT_RELEASED && code != LV_EVENT_PRESS_LOST) { return; }
  if (code == LV_EVENT_PRESS_LOST) { UiEscCalTouch(code, 0U); return; }
  if (s_layout_requested || s_layout_stage != 0U || lv_obj_has_state(s_esc_cal_track, LV_STATE_DISABLED)) { return; }
  indev = lv_indev_get_act();
  if (indev == 0 || lv_indev_get_type(indev) != LV_INDEV_TYPE_POINTER) { return; }
  lv_indev_get_point(indev, &touch);
  lv_obj_get_coords(s_esc_cal_track, &track);
  left = UiEscCalThumbX(&track, 0U);
  width = UiEscCalThumbX(&track, 100U) - left;
  if (width <= 0) { return; }
  offset = LV_CLAMP(0, touch.x - left, width);
  UiEscCalTouch(code, (uint8_t)((offset * 100 + width / 2) / width));
}

/** @brief 数字采用与滑块同一次提交的位置。 */
static void UiEscCalPreview(uint32_t now_ms)
{
  UiEscCalPresent(now_ms);
  if (!s_esc_cal_preview_pending) { return; }
  s_esc_cal_preview_pending = 0U;
  (void)UiFormat(s_esc_cal_preview_text, sizeof(s_esc_cal_preview_text), "Select %u%%", (unsigned)s_esc_cal_draw_percent);
  UiText(s_esc_cal_preview_label, s_esc_cal_preview_text);
}

/** @brief 校准滑条只选择位置，高端还需显式确认。 */
static void UiEscCalAction(Px4Lite_EscCalAction_t action)
{
  if (action == PX4LITE_ESC_HIGH && (s_esc_cal_touched || s_esc_cal_percent != 100U)) { return; }
  s_esc_cal_request = App_RequestEscCalibration(action);
  if (s_esc_cal_request == PX4LITE_OK && action != PX4LITE_ESC_HIGH) {
    s_esc_cal_touched = 0U;
    s_esc_cal_percent = 0U;
    s_esc_cal_frame_due_ms = s_last_tick_ms;
  }
  s_content_pending = 1U;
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
    if (changed & (1UL << PX4LITE_MODULE_IMU)) { s_imu_view = UI_IMU_CLOSED; }
    if (s_current_lvgl_page == DISPLAY_HMI_PAGE_SELF_CHECK &&
        (changed & UI_MODULE_OPEN_MASK & UI_SELF_CHECK_MODULE_LINKS) != 0U) {
      s_layout_requested = 1U;
    }
    if ((changed & (1UL << UiExperimentPageModule())) != 0U) {
      if (s_current_lvgl_page == DISPLAY_HMI_PAGE_HIDDEN) { s_radio_view = UI_RADIO_CLOSED; }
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
      if (snapshot->page_module == PX4LITE_MODULE_LORA) { s_comm_view = UI_COMM_LOCAL; s_radio_view = UI_RADIO_CLOSED; }
      (void)Display_SetHmiPage(s_experiment_pages[i].page);
      break;
    }
  }
}

/** @brief 空速和分包比较固定包长与周期，基准及 LBT 允许选择。 */
static uint8_t UiRadioLocked(void) { return (uint8_t)(s_radio_profile >= PX4LITE_LAB_AIR_4800); }

/** @brief 仅使用当前实际课堂信道，专项请求不携带可编辑的信道。 */
static uint8_t UiRadioClassChannel(void) { return Px4Lite_LoraLabChannelValid(s_comm_state.radio.channel); }

/** @brief 发送以实际读回和已核验的本轮配置为准，不把点击 Apply 当作生效。 */
static uint8_t UiRadioCanStart(void)
{
  const Px4Lite_LabTest_t *test = &s_comm_state.test;
  const Px4Lite_LoRaConfig_t *radio = &s_comm_state.radio;
  return (uint8_t)(test->mode == PX4LITE_LAB_MODE_TEST && test->verified && !test->failed &&
      !test->configuring && !test->draining && !test->running && !radio->busy &&
      test->profile == s_radio_profile && radio->fixed_verified && radio->test_profile == s_radio_profile && UiRadioClassChannel() &&
      Lora_TxPowerAllowed(radio->channel_known, radio->tx_power_dbm));
}

/** @brief 设置只改草稿。切换子页不发送任何请求，运行与回到普通模式由用户分别确认。 */
static void UiRadioClick(const UiButton_t *button)
{
  Px4Lite_LabRequest_t request;
  if (s_current_lvgl_page != DISPLAY_HMI_PAGE_HIDDEN || s_comm_view != UI_COMM_EXPERIMENT ||
      UiExperimentPageClosed() || s_layout_requested || s_layout_stage || s_page_change_requested) { return; }
  App_CopyLoraLab(&s_comm_state);
  if (button->action == UI_ACTION_RADIO_VIEW) {
    if (button->argument == UI_RADIO_SETUP && s_comm_state.test.running) { return; }
    s_radio_view = (uint8_t)button->argument;
    s_layout_requested = 1U;
    return;
  }
  if (button->action == UI_ACTION_RADIO_SETTING && s_radio_view == UI_RADIO_SETUP) {
    switch (button->argument) {
      case UI_RADIO_TARGET: s_radio_target = (uint8_t)((s_radio_target + 1U) % 3U); break;
      case UI_RADIO_PROFILE:
        s_radio_profile = (uint8_t)((s_radio_profile + 1U) % PX4LITE_LAB_PROFILE_COUNT);
        if (UiRadioLocked()) { s_radio_length = 2U; s_radio_interval = 1U; }
        break;
      case UI_RADIO_LENGTH:
        if (!UiRadioLocked()) { s_radio_length = (uint8_t)((s_radio_length + 1U) % (sizeof(s_radio_lengths) / sizeof(s_radio_lengths[0]))); }
        break;
      case UI_RADIO_INTERVAL: if (!UiRadioLocked()) { s_radio_interval = (uint8_t)((s_radio_interval + 1U) % 3U); } break;
      case UI_RADIO_COUNT: s_radio_count = (uint8_t)((s_radio_count + 1U) % 4U); break;
      default: return;
    }
    s_content_pending = 1U;
    return;
  }
  if (button->action != UI_ACTION_RADIO_COMMAND || s_radio_view != UI_RADIO_RUN) { return; }
  s_content_pending = 1U;
  memset(&request, 0, sizeof(request));
  request.operation = (Px4Lite_LabOperation_t)button->argument;
  if (request.operation == PX4LITE_LAB_TEST_START && !UiRadioCanStart()) { return; }
  request.profile = s_radio_profile;
  request.target = s_radio_targets[s_radio_target];
  request.length = s_radio_lengths[s_radio_length];
  request.interval_ms = s_comm_intervals[s_radio_interval];
  request.count = s_radio_counts[s_radio_count].frames;
  s_radio_feedback = App_RequestLoraLab(&request);
  s_radio_feedback_until_ms = s_last_tick_ms + 1500U;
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
    case UI_ACTION_IMU_VIEW: case UI_ACTION_IMU_TOOL:
      UiImuClick(button); break;
    case UI_ACTION_ATTITUDE_SIM:
      UiAttitudeSimClick(button); break;
    case UI_ACTION_ESC_CAL:
      UiEscCalAction((Px4Lite_EscCalAction_t)button->argument); break;
    case UI_ACTION_MOTOR_HOLD:
      UiMotorHoldClick(button); break;
    case UI_ACTION_PAGE:
    case UI_ACTION_BACK:
      if (button->action == UI_ACTION_BACK && s_current_lvgl_page == DISPLAY_HMI_PAGE_ATTITUDE_SIM) {
        UiRequestPage(DISPLAY_HMI_PAGE_DETAILS);
        break;
      }
      if (button->action == UI_ACTION_BACK && s_imu_view != UI_IMU_CLOSED) {
        s_imu_view = UiImuParent();
        s_layout_requested = 1U;
        break;
      }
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
    case UI_ACTION_RADIO_VIEW: case UI_ACTION_RADIO_SETTING: case UI_ACTION_RADIO_COMMAND:
      UiRadioClick(button); break;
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
      s_motor_held = 0U;
      s_details_kind = (uint8_t)((s_details_kind + 1U) % UI_DETAILS_COUNT);
      s_layout_requested = 1U; break;
    case UI_ACTION_MOTOR_CHANNEL:
      s_motor_selected = (uint8_t)((s_motor_selected + 1U) % 4U); s_content_pending = 1U; break;
    case UI_ACTION_MOTOR_STEP:
      if (!UiMotorInputReady()) { break; }
      if (s_motor_held != 0U) { s_motor_held = 0U; s_layout_requested = 1U; }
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
    case UI_ACTION_ATTITUDE: UiAttitudeClick((Px4Lite_AttitudeAction_t)button->argument); break;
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
  for (i = 0U; i < sizeof(s_panels) / sizeof(s_panels[0]); i++) {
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
  s_esc_cal_track = lv_obj_create(s_screen);
  lv_obj_remove_style_all(s_esc_cal_track);
  lv_obj_add_style(s_esc_cal_track, &s_base_style, 0);
  UiInitGeometry(s_esc_cal_track);
  lv_obj_add_event_cb(s_esc_cal_track, UiEscCalSliderEvent, LV_EVENT_ALL, 0);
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
  for (i = 0U; i < sizeof(s_panels) / sizeof(s_panels[0]); i++) { lv_obj_add_flag(s_panels[i], LV_OBJ_FLAG_HIDDEN); }
  for (i = 0U; i < 4U; i++) {
    lv_obj_add_flag(s_motor_pwm_bars[i], LV_OBJ_FLAG_HIDDEN);
    s_motor_slider_dragging[i] = 0U; s_motor_touch_valid[i] = 0U;
    s_motor_pulse_labels[i] = 0;
  }
  lv_obj_add_flag(s_attitude_obj, LV_OBJ_FLAG_HIDDEN);
  if (s_esc_cal_track) { lv_obj_add_flag(s_esc_cal_track, LV_OBJ_FLAG_HIDDEN); }
  LvPortDisp_SetEscTrackArea(0U, 0U, 0U, 0U);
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
  else if (s_current_lvgl_page == DISPLAY_HMI_PAGE_DETAILS) { title = s_imu_view ? "Measurement" : "Details"; }
#if PX4LITE_ENABLE_LOCAL_CAPTURE
  else if (s_current_lvgl_page == DISPLAY_HMI_PAGE_NMEA) { title = "GNSS Frames"; }
#endif
  else if (s_current_lvgl_page == DISPLAY_HMI_PAGE_SERIAL) { title = "Serial"; }
  else if (s_current_lvgl_page == DISPLAY_HMI_PAGE_ATTITUDE_SIM) { title = "Attitude Sim"; }
  else if (s_current_lvgl_page == DISPLAY_HMI_PAGE_ESC_CAL) { title = "ESC Cal"; }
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
    lv_obj_clear_flag(s_dots[i], LV_OBJ_FLAG_HIDDEN);
  }
  s_next_gnss_status_ms = s_next_status_ms = s_last_tick_ms;
  UiRefreshSelfCheck(s_last_tick_ms);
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
  UiPanel(0U, 8, 62, 784, UI_OPERATION_PANEL_HEIGHT);
  UiValueRow(UI_SUPPLY_VOLTAGE_ID, "Voltage", 28, 103, 140);
  UiValueRow(UI_SUPPLY_CURRENT_ID, "Current", 28, 179, 140);
  UiValueRow(DISPLAY_HMI_VAR_INPUT_POWER_MW, "Power", 28, 255, 140);
  UiValueRow(DISPLAY_HMI_VAR_TEMPERATURE, "Temp", 414, 103, 140);
  UiValueRow(DISPLAY_HMI_VAR_HUMIDITY, "Humidity", 414, 179, 140);
  UiValueRow(DISPLAY_HMI_VAR_PRESSURE, "Pressure", 414, 255, 140);
  (void)UiButton("Details >", 614, UI_OPERATION_ACTION_Y, 162, UI_OPERATION_ACTION_HEIGHT,
                 UI_ACTION_PAGE, DISPLAY_HMI_PAGE_DETAILS, 0x173749);
}

/** @brief 姿态页始终保留仪表；无数据由绘制回调灰显，校准状态不随观察冻结。 */
static void Display_LvglLayoutAttitude(void)
{
  uint8_t closed = UiExperimentPageClosed();
  UiPanel(0U, 8, 62, 284, UI_OPERATION_PANEL_HEIGHT);
  UiPanel(1U, 300, 62, 492, UI_OPERATION_PANEL_HEIGHT);
  lv_obj_set_pos(s_attitude_obj, 26, 64); lv_obj_set_size(s_attitude_obj, 258, 258);
  lv_obj_clear_flag(s_attitude_obj, LV_OBJ_FLAG_HIDDEN);
  s_page_info = UiLabel("", 314, 77, 298, &lv_font_montserrat_14, UI_COLOR_ACCENT);
  UiMainReading(DISPLAY_HMI_VAR_ROLL, "Roll", 314, 113, 145);
  UiMainReading(DISPLAY_HMI_VAR_PITCH, "Pitch", 470, 113, 145);
  UiMainReading(DISPLAY_HMI_VAR_YAW, "Relative yaw", 630, 113, 145);
  s_row_labels[0] = UiLabel(closed ? "Accel mg   X N/A   Y N/A   Z N/A" : "Accel mg   N/A",
                           314, 185, 462, &lv_font_montserrat_14, UI_COLOR_TEXT);
  s_row_labels[1] = UiLabel(closed ? "Gyro mdps   X N/A   Y N/A   Z N/A" : "Gyro mdps   N/A",
                           314, 222, 462, &lv_font_montserrat_14, UI_COLOR_TEXT);
  s_row_labels[2] = UiLabel(closed ? "Sample age N/A   Interval N/A" : "Sample age N/A",
                           314, 259, 462, &lv_font_montserrat_14, UI_COLOR_MUTED);
  if (closed) {
    (void)UiLabel("Calibration N/A", 314, 296, 460, &display_lvgl_font_zh_16, UI_COLOR_TEXT);
  } else {
    UiValue(DISPLAY_HMI_VAR_ATTITUDE_PHASE, 314, 296, 207);
    s_row_labels[3] = UiLabel("", 526, 296, 250, &lv_font_montserrat_14, UI_COLOR_ACCENT);
    s_bias_disabled = 0U;
    (void)UiButton("IMU >", 672, 68, 104, 40, UI_ACTION_PAGE, DISPLAY_HMI_PAGE_DETAILS, 0x173749);
    (void)UiButton("BIAS", 310, UI_OPERATION_ACTION_Y, 145, UI_OPERATION_ACTION_HEIGHT,
                   UI_ACTION_ATTITUDE, PX4LITE_ATTITUDE_ACTION_BIAS, 0x173749);
    (void)UiButton("ZERO", 470, UI_OPERATION_ACTION_Y, 145, UI_OPERATION_ACTION_HEIGHT,
                   UI_ACTION_ATTITUDE, PX4LITE_ATTITUDE_ACTION_ZERO, 0x173749);
    (void)UiButton("RESTORE", 630, UI_OPERATION_ACTION_Y, 145, UI_OPERATION_ACTION_HEIGHT,
                   UI_ACTION_ATTITUDE, PX4LITE_ATTITUDE_ACTION_RESTORE, 0x173749);
  }
}

/** @brief 正常GNSS页面保留定位字段、物理单位和原有测量/捕获入口。 */
static void Display_LvglLayoutGnss(void)
{
  uint8_t closed = UiExperimentPageClosed();
  UiPanel(0U, 8, 62, 474, UI_OPERATION_PANEL_HEIGHT);
  UiPanel(1U, 490, 62, 302, UI_OPERATION_PANEL_HEIGHT);
  s_page_info = UiLabel("", 26, 78, 432, &lv_font_montserrat_14, UI_COLOR_ACCENT);
  UiMainReading(DISPLAY_HMI_VAR_LATITUDE, "Latitude (deg)", 26, 115, 207);
  UiMainReading(DISPLAY_HMI_VAR_LONGITUDE, "Longitude (deg)", 245, 115, 215);
  UiValueRow(DISPLAY_HMI_VAR_ALTITUDE, "Altitude", 26, 192, 134);
  UiValueRow(DISPLAY_HMI_VAR_GNSS_SPEED, "Ground speed", 26, 240, 134);
  s_row_labels[1] = UiLabel("Course N/A", 26, 288, 430, &lv_font_montserrat_14, UI_COLOR_TEXT);
  s_row_labels[0] = UiLabel("Position age N/A", 26, 336, 230, &lv_font_montserrat_14, UI_COLOR_MUTED);
  UiMainReading(DISPLAY_HMI_VAR_GNSS_FIX, "Fix", 508, 78, 265);
  UiValueRow(DISPLAY_HMI_VAR_GNSS_SAT_COUNT, "Sats used", 508, 156, 88);
  UiValueRow(DISPLAY_HMI_VAR_GNSS_HDOP, "HDOP", 508, 204, 88);
  UiValueRow(DISPLAY_HMI_VAR_GNSS_TIME, "UTC", 508, 252, 88);
#if PX4LITE_ENABLE_LOCAL_CAPTURE
  if (!closed) { (void)UiButton("Frames >", 497, UI_OPERATION_ACTION_Y, 126, UI_OPERATION_ACTION_HEIGHT,
                                UI_ACTION_PAGE, DISPLAY_HMI_PAGE_NMEA, 0x173749); }
#endif
  if (!closed) { (void)UiButton("Details >", 633, UI_OPERATION_ACTION_Y, 145, UI_OPERATION_ACTION_HEIGHT,
                                UI_ACTION_PAGE, DISPLAY_HMI_PAGE_DETAILS, 0x173749); }
}

/** @brief 固定池容纳四个动作按钮；锁状态来自本机App，解锁不会隐式提交油门。 */
static void Display_LvglLayoutMotor(void)
{
  uint8_t i;
  UiButton_t *mode;
  static const char * const names[4] = {"Motor 1", "Motor 2", "Motor 3", "Motor 4"};
  UiPanel(0U, 8, 62, 784, UI_OPERATION_PANEL_HEIGHT);
  mode = UiButton("", 548, 76, 108, 42, UI_ACTION_MOTOR_MODE, 0, 0x173749);
  (void)UiButton("ESC Cal >", 676, 5, 112, 48, UI_ACTION_PAGE, DISPLAY_HMI_PAGE_ESC_CAL, 0x173749);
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
    UiValue(target, x - 12, 270, 112);
    UiValue((Display_HmiVariableId_t)(DISPLAY_HMI_VAR_MOTOR_PWM_1 + i), x - 12, 310, 112);
    s_motor_pulse_labels[i] = UiLabel(s_motor_pulse_valid[i] ? s_motor_pulse_text[i] : "N/A", x - 12, 350, 112, &lv_font_montserrat_14, UI_COLOR_MUTED);
  }
  (void)UiButton("Ramp up", 548, 179, 228, 40, UI_ACTION_RAMP, 0, 0x173749);
  (void)UiButton("E-Stop", 548, 229, 228, 70, UI_ACTION_ESTOP, 0, 0x782538);
  (void)UiButton("Ramp down", 548, 309, 228, 46, UI_ACTION_DOWN, 0, 0x214C36);
  (void)UiButton("Lock N/A", 548, UI_OPERATION_ACTION_Y, 228, UI_OPERATION_ACTION_HEIGHT,
                 UI_ACTION_MOTOR_LOCK, 0, 0x173749);
  UiMotorLockControls();
}

/** @brief 记录详情、设置和清除确认均返回所属视图，不中断周期采集。 */
static uint8_t UiImuParent(void)
{
  if (s_imu_view == UI_IMU_CONFIRM) { return UI_IMU_SETUP; }
  if (s_imu_view > UI_IMU_RECORDS) { return UI_IMU_RECORDS; }
  return s_imu_view == UI_IMU_RECORDS ? UI_IMU_DATA : UI_IMU_CLOSED;
}

/** @brief 仅编辑记录草稿或浏览位置。选中行在本页循环，翻页后落到新页首行。 */
static void UiImuRecordEdit(const UiButton_t *button)
{
  uint8_t first = (uint8_t)(s_record_selected / UI_RECORD_ROWS * UI_RECORD_ROWS);
  s_record_rendered = 255U;
  switch (button->argument) {
    case UI_IMU_FIELD:
      s_record_field = (uint8_t)((s_record_field + 1U) % (IMULAB_GROUPS + 1U));
      break;
    case UI_IMU_PREV_PAGE: s_record_selected = 0U; break;
    case UI_IMU_NEXT_PAGE:
      if (s_imu_lab.record_count > UI_RECORD_ROWS) { s_record_selected = UI_RECORD_ROWS; }
      break;
    case UI_IMU_SELECT:
      if (++s_record_selected >= s_imu_lab.record_count || s_record_selected >= first + UI_RECORD_ROWS) {
        s_record_selected = first;
      }
      break;
    case UI_IMU_PREV: if (s_record_selected) { --s_record_selected; } break;
    case UI_IMU_NEXT:
      if (s_record_selected + 1U < s_imu_lab.record_count) { ++s_record_selected; }
      break;
    case UI_IMU_REC_DELAY:
      s_record_delay = (uint8_t)((s_record_delay + 1U) % sizeof(s_imu_delays));
      UiText(button->label, s_imu_delay_text[s_record_delay]);
      break;
    case UI_IMU_INTERVAL:
      s_record_interval = (uint8_t)((s_record_interval + 1U) % sizeof(s_record_intervals));
      UiText(button->label, s_record_gap_labels[s_record_interval]);
      break;
    case UI_IMU_SAMPLES:
      s_record_samples = (uint8_t)(s_record_samples % IMULAB_RECORD_CAPACITY + 1U);
      UiText(button->label, s_record_count_labels[s_record_samples - 1U]);
      break;
    default: break;
  }
}

/** @brief 仅本机详情页明确点击时发命令。切换读数和统计组不会触发清零或结束。 */
static void UiImuClick(const UiButton_t *button)
{
  static const uint16_t tau_ms[] = {100U, 250U, 490U, 1000U, 2000U};
  Px4Lite_ImuLabRequest_t request;
  uint8_t i;
  if (s_layout_requested || s_layout_stage || s_page_change_requested ||
      s_current_lvgl_page != DISPLAY_HMI_PAGE_DETAILS || s_details_kind != UI_DETAILS_IMU ||
      UiExperimentPageClosed()) { return; }
  if (button->action == UI_ACTION_IMU_VIEW) {
    s_imu_view = (uint8_t)button->argument;
    s_layout_requested = 1U;
    return;
  }
  if (!s_imu_view) { return; }
  s_content_pending = 1U;
  if (button->argument >= UI_IMU_FIELD && button->argument != UI_IMU_SAVE_ONE) {
    UiImuRecordEdit(button);
    return;
  }
  if (button->argument == UI_IMU_GROUP) {
    s_imu_group = (uint8_t)((s_imu_group + 1U) % (IMULAB_GROUPS + 1U));
    return;
  }
  if (button->argument == UI_IMU_DELAY) {
    s_imu_delay_index = (uint8_t)((s_imu_delay_index + 1U) % sizeof(s_imu_delays));
    UiText(button->label, s_imu_delay_text[s_imu_delay_index]);
    return;
  }
  if (button->argument == UI_IMU_TIME) {
    s_imu_time_index = (uint8_t)((s_imu_time_index + 1U) % sizeof(s_imu_times));
    UiText(button->label, s_imu_time_text[s_imu_time_index]);
    return;
  }
  memset(&request, 0, sizeof(request));
  request.action = (uint8_t)button->argument;
  if (request.action == UI_IMU_SAVE_ONE || request.action == IMULAB_RECORD) {
    request.action = IMULAB_RECORD;
    request.samples = button->argument == UI_IMU_SAVE_ONE ? 1U : s_record_samples;
    request.delay_s = button->argument == UI_IMU_SAVE_ONE ? 0U : s_imu_delays[s_record_delay];
    request.interval_s = s_record_intervals[s_record_interval];
  } else if (request.action == IMULAB_RECORD_CLEAR) {
    if (s_imu_view != UI_IMU_CONFIRM) { return; }
  } else if (request.action == IMULAB_START || request.action == IMULAB_LATCH) {
    request.delay_s = s_imu_delays[s_imu_delay_index];
    if (request.action == IMULAB_START) { request.duration_s = s_imu_times[s_imu_time_index]; }
  } else if (request.action == IMULAB_TAU) {
    for (i = 0U; i < sizeof(tau_ms)/sizeof(tau_ms[0]) && tau_ms[i] <= s_imu_lab.tau_ms; i++) {}
    request.tau_ms = i < sizeof(tau_ms)/sizeof(tau_ms[0]) ? tau_ms[i] : tau_ms[0];
  } else if (request.action == UI_IMU_DEFAULT) {
    request.action = IMULAB_TAU;
    request.tau_ms = 490U;
  }
  s_imu_notice = (uint8_t)App_RequestImuLab(&request);
  s_imu_notice_until_ms = s_last_tick_ms + 1200U;
  if (request.action == IMULAB_RECORD_CLEAR && s_imu_notice == PX4LITE_OK) {
    s_record_selected = 0U;
    s_imu_view = UI_IMU_RECORDS;
    s_layout_requested = 1U;
  }
}

/** @brief 格式化同一帧的传感器、补偿和算法结果，不读取主屏相对显示模型。 */
static void UiImuFrame(const Px4Lite_ImuLabFrame_t *f)
{
  if (!f->valid) {
    (void)UiFormat(s_row_text[1], UI_ROW_TEXT_LEN, "No fresh IMU sample. Check the sensor.");
    return;
  }
  (void)UiFormat(s_row_text[1], UI_ROW_TEXT_LEN, "#%lu  at %lu ms / dt %u us / %.2f C / %s %s / %s",
                 (unsigned long)f->sequence, (unsigned long)f->sample_ms, (unsigned int)f->period_us,
                 (double)f->temp_cdeg / 100.0, UiBiasName(f->bias_mode),
                 f->bias_valid ? "applied" : "raw", f->still ? "Still" : "Not still");
  if (s_imu_view == UI_IMU_DATA || s_imu_view == UI_IMU_REVIEW) {
    (void)UiFormat(s_row_text[2], UI_ROW_TEXT_LEN, "Accel (mg)     X %.0f    Y %.0f    Z %.0f      Norm %.3f g",
                   (double)f->accel[0], (double)f->accel[1], (double)f->accel[2], (double)f->norm_g);
    (void)UiFormat(s_row_text[3], UI_ROW_TEXT_LEN, "Gyro (deg/s)       X %.3f    Y %.3f    Z %.3f",
                   (double)f->gyro[0], (double)f->gyro[1], (double)f->gyro[2]);
    if (f->bias_valid) {
      (void)UiFormat(s_row_text[4], UI_ROW_TEXT_LEN, "Bias (deg/s)        X %.3f    Y %.3f    Z %.3f",
                     (double)f->bias[0], (double)f->bias[1], (double)f->bias[2]);
    } else { (void)UiFormat(s_row_text[4], UI_ROW_TEXT_LEN, "%s",
                f->bias_mode == PX4LITE_BIAS_OFF ? "Bias OFF. Corrected equals raw gyro." :
                "Bias not set. No gyro correction applied."); }
    (void)UiFormat(s_row_text[5], UI_ROW_TEXT_LEN, "Corrected (deg/s)    X %.3f    Y %.3f    Z %.3f",
                   (double)f->corr[0], (double)f->corr[1], (double)f->corr[2]);
    (void)UiFormat(s_row_text[6], UI_ROW_TEXT_LEN, "System (deg)    Roll %.2f    Pitch %.2f    Rel yaw %.2f",
                   (double)f->system[0], (double)f->system[1], (double)f->system[2]);
  } else {
    (void)UiFormat(s_row_text[2], UI_ROW_TEXT_LEN, "Accel tilt (deg)      Roll %.2f     Pitch %.2f     Norm %.3f g",
                   (double)f->tilt[0], (double)f->tilt[1], (double)f->norm_g);
    (void)UiFormat(s_row_text[3], UI_ROW_TEXT_LEN, "Gyro only (deg)     Roll %.2f     Pitch %.2f",
                   (double)f->integral[0], (double)f->integral[1]);
    (void)UiFormat(s_row_text[4], UI_ROW_TEXT_LEN, "Fusion (deg)    Roll %.2f     Pitch %.2f",
                   (double)f->fusion[0], (double)f->fusion[1]);
    (void)UiFormat(s_row_text[5], UI_ROW_TEXT_LEN, "System (deg)    Roll %.2f    Pitch %.2f    Rel yaw %.2f",
                   (double)f->system[0], (double)f->system[1], (double)f->system[2]);
    (void)UiFormat(s_row_text[6], UI_ROW_TEXT_LEN, "Filter tau %u ms     Alpha %.4f     Accel trust %.1f%%",
                   (unsigned int)f->tau_ms, (double)f->alpha, (double)f->trust * 100.0);
  }
}

/** @brief 每次只投影一个统计组。最后一个视图展示三轴补偿后单轴积分，单位度。 */
static void UiImuStats(void)
{
  static const char * const axes[6] = {"X", "Y", "Z", "Roll", "Pitch", "Yaw"};
  uint8_t i;
  if (!s_imu_lab.count) {
    (void)UiFormat(s_row_text[1], UI_ROW_TEXT_LEN, "No samples. Start measures all groups together.");
    return;
  }
  if (s_imu_group == IMULAB_GROUPS) {
    (void)UiFormat(s_row_text[1], UI_ROW_TEXT_LEN, "Corrected gyro / single axis integrals (deg)");
    for (i = 0U; i < 3U; i++) {
      (void)UiFormat(s_row_text[i+2U], UI_ROW_TEXT_LEN, "%s     Net %.3f       Total travel %.3f",
                     axes[i], (double)s_imu_lab.net[i], (double)s_imu_lab.travel[i]);
    }
    return;
  }
  for (i = 0U; i < (s_imu_group <= IMULAB_SYSTEM ? 3U : 2U); i++) {
    const Px4Lite_ImuLabStat_t *s = &s_imu_lab.stat[i];
    const char *axis = axes[i + (s_imu_group >= IMULAB_SYSTEM ? 3U : 0U)];
    (void)UiFormat(s_row_text[1U + 2U*i], UI_ROW_TEXT_LEN, "%s     First %.3f    Last %.3f    Min %.3f    Max %.3f",
                   axis, (double)s->first, (double)s->last, (double)s->min, (double)s->max);
    (void)UiFormat(s_row_text[2U + 2U*i], UI_ROW_TEXT_LEN, "        Mean %.3f    SD %.3f    Max deviation %.3f",
                   (double)s->mean, (double)s->sd, (double)s->max_dev);
  }
  if (s_imu_group == IMULAB_FUSION) {
    (void)UiFormat(s_row_text[5], UI_ROW_TEXT_LEN, "Measured tau %u ms   /   Current setting %u ms",
                   (unsigned int)s_imu_lab.measured_tau_ms, (unsigned int)s_imu_lab.tau_ms);
  }
}

/** @brief 每个表格单元格借用相应行的余下文本空间，避免增加整页字符串或帧缓存。 */
static void UiImuRecordCells(uint8_t row, const float *values)
{
  uint8_t i;
  for (i = 0U; i < 3U; ++i) {
    char *text = s_row_text[row] + UI_RECORD_TEXT + i * UI_RECORD_CELL;
    if (row == 1U) {
      static const char * const names[] = {"X", "Y", "Z", "Roll", "Pitch", "Rel yaw"};
      uint8_t angle = (uint8_t)(s_record_field >= IMULAB_SYSTEM && s_record_field < IMULAB_GROUPS);
      (void)UiFormat(text, UI_RECORD_CELL, "%s", angle && i == 2U && s_record_field != IMULAB_SYSTEM ?
                     "" : names[i + (angle ? 3U : 0U)]);
    } else if (!values || (i == 2U && s_record_field > IMULAB_SYSTEM && s_record_field < IMULAB_GROUPS)) {
      (void)UiFormat(text, UI_RECORD_CELL, "%s", "");
    } else {
      (void)UiFormat(text, UI_RECORD_CELL, s_record_field == IMULAB_ACCEL ? "%.0f" : "%.3f", (double)values[i]);
    }
    UiText(s_labels[s_record_first_cell + (row-1U) * 3U + i], text);
  }
}

/** @brief 五行表格只在内容变化时读，每次覆盖同一显示快照内的帧。时间为采样开机毫秒。 */
static void UiImuRecordTable(uint8_t count)
{
  static const char * const fields[] = {
    "Accel (mg)", "Gyro (deg/s)", "Corrected (deg/s)", "System (deg)",
    "Accel tilt (deg)", "Gyro only (deg)", "Fusion (deg)", "Bias (deg/s)"
  };
  uint8_t row, first = (uint8_t)(s_record_selected / UI_RECORD_ROWS * UI_RECORD_ROWS);
  (void)UiFormat(s_page_info_text, sizeof(s_page_info_text), "%s    %u/%u saved    Page %u/2",
                 fields[s_record_field], (unsigned int)count, (unsigned int)IMULAB_RECORD_CAPACITY,
                 (unsigned int)(first / UI_RECORD_ROWS + 1U));
  if (s_record_rendered == count) { s_row_written |= 0x7EU; return; }
  s_record_rendered = count;
  (void)UiFormat(s_row_text[1], UI_RECORD_TEXT, "No.    Boot time (ms)");
  UiImuRecordCells(1U, 0);
  for (row = 2U; row < 2U + UI_RECORD_ROWS; row++) {
    uint8_t index = (uint8_t)(first + row - 2U);
    Px4Lite_ImuLabFrame_t *f = &s_imu_lab.frame;
    const float *v = 0;
    if (index < count) {
      if (App_CopyImuRecord(index, f) == PX4LITE_OK && f->valid) {
        (void)UiFormat(s_row_text[row], UI_RECORD_TEXT, "%s%02u      %lu",
                       index == s_record_selected ? "> " : "    ", (unsigned int)index+1U, (unsigned long)f->sample_ms);
        switch (s_record_field) {
          case IMULAB_ACCEL: v = f->accel; break;
          case IMULAB_GYRO: v = f->gyro; break;
          case IMULAB_CORR: v = f->corr; break;
          case IMULAB_SYSTEM: v = f->system; break;
          case IMULAB_TILT: v = f->tilt; break;
          case IMULAB_INTEGRAL: v = f->integral; break;
          case IMULAB_FUSION: v = f->fusion; break;
          default:
            if (f->bias_valid) { v = f->bias; }
            else { (void)UiFormat(s_row_text[row], UI_RECORD_TEXT, "%s   N/A", s_row_text[row]); }
            break;
        }
      } else {
        (void)UiFormat(s_row_text[row], UI_RECORD_TEXT, "%02u     N/A", (unsigned int)index+1U);
        s_record_rendered = 255U;
      }
    } else { (void)UiFormat(s_row_text[row], UI_RECORD_TEXT, "%s", ""); }
    UiImuRecordCells(row, v);
  }
}

/** @brief 记录与保持、统计互不覆盖，展示独立回执及本轮剩余倒计时。 */
static void UiImuRecords(void)
{
  static const char * const states[] = {"Ready", "Waiting", "Recording", "Done", "PARTIAL"};
  uint8_t count = s_imu_lab.record_count;
  uint8_t phase = s_imu_lab.record_phase;
  const char *hint = "Records use live samples. Hold and statistics stay separate.";
  if (s_record_selected >= count) { s_record_selected = count ? (uint8_t)(count - 1U) : 0U; }
  if (phase == IMULAB_WAIT || phase == IMULAB_RUNNING) {
    (void)UiFormat(s_row_text[0], UI_ROW_TEXT_LEN, "%s    %u/%u saved    Next in %.1f s    Interval %u s",
                   states[phase], (unsigned int)count, (unsigned int)s_imu_lab.record_target,
                   (double)s_imu_lab.record_remaining_ms/1000.0, (unsigned int)s_imu_lab.record_interval_s);
    hint = "Capture in progress. Stop from Setup to keep completed records.";
  } else {
    (void)UiFormat(s_row_text[0], UI_ROW_TEXT_LEN, "%s    %u/%u saved in RAM    Power off clears records.",
                   phase <= IMULAB_PARTIAL ? states[phase] : "N/A", (unsigned int)count, (unsigned int)IMULAB_RECORD_CAPACITY);
  }
  if (s_imu_view == UI_IMU_CONFIRM) {
    (void)UiFormat(s_page_info_text, sizeof(s_page_info_text), "Clear IMU Records?");
    (void)UiFormat(s_row_text[2], UI_ROW_TEXT_LEN, "Delete all %u saved IMU records? This cannot be undone.", (unsigned int)count);
    (void)UiFormat(s_row_text[4], UI_ROW_TEXT_LEN, "Hold, statistics and SD files are unaffected.");
    hint = "Cancel to keep all records.";
  } else if (s_imu_view == UI_IMU_SETUP) {
    (void)UiFormat(s_page_info_text, sizeof(s_page_info_text), "IMU Records / Setup");
    (void)UiFormat(s_row_text[2], UI_ROW_TEXT_LEN, "Plan     Delay %u s     Count %u     Every %u s",
                   (unsigned int)s_imu_delays[s_record_delay], (unsigned int)s_record_samples,
                   (unsigned int)s_record_intervals[s_record_interval]);
    (void)UiFormat(s_row_text[3], UI_ROW_TEXT_LEN, "One sample uses delay only. The interval applies after the first sample.");
    (void)UiFormat(s_row_text[5], UI_ROW_TEXT_LEN, "New records append to this list. Clear only removes IMU records.");
    if (phase != IMULAB_WAIT && phase != IMULAB_RUNNING && count + s_record_samples > IMULAB_RECORD_CAPACITY) {
      hint = "Not enough slots. Reduce Count or clear saved records.";
    }
  } else if (s_imu_view == UI_IMU_RECORDS) {
    UiImuRecordTable(count);
    if (count >= IMULAB_RECORD_CAPACITY) { hint = "Memory full. Use Setup to clear records after copying your data."; }
    else if (!count && phase != IMULAB_WAIT) { hint = "Capture one now or use Setup for delayed and periodic recording."; }
  } else {
    (void)UiFormat(s_page_info_text, sizeof(s_page_info_text), "Record %u/%u   %s   /   ZERO excluded",
                   (unsigned int)s_record_selected+1U, (unsigned int)count,
                   s_imu_view == UI_IMU_REVIEW ? "Sensor Data" : "Attitude");
    if (s_record_selected < count && App_CopyImuRecord(s_record_selected, &s_imu_lab.frame) == PX4LITE_OK &&
        s_imu_lab.frame.valid) { UiImuFrame(&s_imu_lab.frame); }
    else { (void)UiFormat(s_row_text[1], UI_ROW_TEXT_LEN, "Record unavailable. Return to the table."); }
  }
  if ((int32_t)(s_imu_notice_until_ms - s_last_tick_ms) > 0 && s_imu_notice != PX4LITE_OK) {
    hint = s_imu_notice == PX4LITE_BUSY ? "Busy. Retry the request." : "Request rejected. Check the IMU.";
  } else if (s_imu_lab.pending) { hint = "Request queued"; }
  else if (s_imu_lab.record_result == PX4LITE_STALE || s_imu_lab.record_result == PX4LITE_NOT_READY) {
    hint = "Missing data. Check IMU connectivity. Earlier records were kept.";
  } else if (s_imu_lab.record_result == PX4LITE_BUSY) { hint = "Recording busy. Stop before changing the plan."; }
  else if (s_imu_lab.record_result == PX4LITE_OVERFLOW) { hint = "Not enough slots. No records were overwritten."; }
  (void)UiFormat(s_row_text[7], UI_ROW_TEXT_LEN, "%s", hint);
}

/** @brief 根据上轮已确认的阶段禁用冲突操作，界面不改后台状态。 */
static void UiImuButtons(uint8_t ready)
{
  uint8_t i;
  App_AttitudeStatus_t st;
  uint8_t known = (uint8_t)(App_CopyAttitudeStatus(&st) == PX4LITE_OK);
  uint8_t calibrating = (uint8_t)(!known || UiBiasCalibrating(&st));
  uint8_t measuring = (uint8_t)(s_imu_lab.phase == IMULAB_WAIT || s_imu_lab.phase == IMULAB_RUNNING);
  uint8_t saving = (uint8_t)(s_imu_lab.record_phase == IMULAB_WAIT || s_imu_lab.record_phase == IMULAB_RUNNING);
  uint8_t count = s_imu_lab.record_count;
  for (i = UI_NAV_COUNT; i < s_button_used; i++) {
    UiButton_t *b = &s_buttons[i];
    uint8_t disabled = (uint8_t)(!ready || s_imu_lab.pending);
    uint16_t bit = (uint16_t)(1U << i);
    if (b->action == UI_ACTION_ATTITUDE && b->argument == PX4LITE_ATTITUDE_ACTION_MODE) {
      static const char * const labels[] = {"Bias AUTO >", "Bias OFF >", "Bias MANUAL >"};
      UiText(b->label, known && st.bias_mode <= PX4LITE_BIAS_MANUAL ? labels[st.bias_mode] : "Bias N/A");
      disabled |= (uint8_t)(!known || UiBiasBlocked(&st, 1U) || measuring || saving || s_imu_lab.latch_pending);
    } else if (b->action == UI_ACTION_IMU_VIEW && b->argument == UI_IMU_CONFIRM) {
      disabled |= (uint8_t)(!count || saving);
    } else if (b->action == UI_ACTION_IMU_VIEW && b->argument == UI_IMU_REVIEW) {
      disabled |= (uint8_t)!count;
    } else if (b->action != UI_ACTION_IMU_TOOL) { continue; }
    else switch (b->argument) {
      case UI_IMU_FIELD: disabled = (uint8_t)!ready; break;
      case UI_IMU_PREV_PAGE: disabled |= (uint8_t)(s_record_selected < UI_RECORD_ROWS); break;
      case UI_IMU_NEXT_PAGE:
        disabled |= (uint8_t)(count <= UI_RECORD_ROWS || s_record_selected >= UI_RECORD_ROWS); break;
      case UI_IMU_SELECT: disabled |= (uint8_t)(count <= 1U); break;
      case UI_IMU_PREV: disabled |= (uint8_t)!s_record_selected; break;
      case UI_IMU_NEXT: disabled |= (uint8_t)(s_record_selected+1U >= count); break;
      case UI_IMU_SAVE_ONE: disabled |= (uint8_t)(calibrating || saving || count >= IMULAB_RECORD_CAPACITY); break;
      case UI_IMU_SAMPLES: case UI_IMU_INTERVAL: case UI_IMU_REC_DELAY: disabled |= saving; break;
      case IMULAB_RECORD:
        UiText(b->label, s_record_samples == 1U ? "Capture" : "Start");
        disabled |= (uint8_t)(calibrating || saving || count+s_record_samples > IMULAB_RECORD_CAPACITY);
        break;
      case IMULAB_RECORD_STOP: disabled |= (uint8_t)!saving; break;
      case IMULAB_RECORD_CLEAR: disabled |= (uint8_t)(!count || saving); break;
      case UI_IMU_GROUP: disabled = 0U; break;
      case UI_IMU_DELAY: disabled |= s_imu_lab.latch_pending; break;
      case IMULAB_LIVE: disabled |= (uint8_t)(!s_imu_lab.held && !s_imu_lab.latch_pending); break;
      case IMULAB_LATCH: disabled |= (uint8_t)(calibrating || s_imu_lab.latch_pending); break;
      case IMULAB_START: disabled |= (uint8_t)(calibrating || measuring); break;
      case IMULAB_STOP: disabled |= (uint8_t)!measuring; break;
      case IMULAB_TAU: case UI_IMU_DEFAULT: case IMULAB_INIT:
        disabled |= (uint8_t)(calibrating || measuring || s_imu_lab.held || s_imu_lab.latch_pending); break;
      default: disabled |= measuring; break;
    }
    if ((s_imu_disabled & bit) == (disabled ? bit : 0U)) { continue; }
    if (disabled) {
      s_imu_disabled |= bit;
      lv_obj_add_state(b->obj, LV_STATE_DISABLED);
      lv_obj_set_style_bg_color(b->obj, lv_color_hex(0x38424BU), 0);
    } else {
      uint8_t stop = (uint8_t)(b->action == UI_ACTION_IMU_TOOL &&
                               (b->argument == IMULAB_STOP || b->argument == IMULAB_RECORD_STOP ||
                                b->argument == IMULAB_RECORD_CLEAR));
      uint8_t start = (uint8_t)(b->action == UI_ACTION_IMU_TOOL &&
                                (b->argument == IMULAB_START || b->argument == IMULAB_LATCH ||
                                 b->argument == IMULAB_RECORD || b->argument == UI_IMU_SAVE_ONE));
      s_imu_disabled &= (uint16_t)~bit;
      lv_obj_clear_state(b->obj, LV_STATE_DISABLED);
      lv_obj_set_style_bg_color(b->obj, lv_color_hex(stop ? 0x782538U : (start ? 0x214C36U : 0x173749U)), 0);
    }
  }
  if (ready && s_imu_view <= UI_IMU_SETUP && (calibrating ||
      (s_imu_view == UI_IMU_DATA && st.phase == PX4LITE_ATTITUDE_FAILED && st.action == PX4LITE_ATTITUDE_ACTION_BIAS))) {
    if (!known) { (void)UiFormat(s_row_text[7], UI_ROW_TEXT_LEN, "Bias status unavailable"); }
    else if (calibrating) {
      (void)UiFormat(s_row_text[7], UI_ROW_TEXT_LEN, "%s bias: keep still   %u%%",
                     UiBiasName(st.bias_mode), (unsigned int)st.progress);
    } else {
      (void)UiFormat(s_row_text[7], UI_ROW_TEXT_LEN, "%s calibration failed. %s",
                     UiBiasName(st.bias_mode), st.bias_valid ? "Previous correction kept." : "No correction applied.");
    }
    UiText(s_row_labels[7], s_row_text[7]);
  }
}

/** @brief 显示任务按 5 Hz 复制一份快照。过期时不沿用上轮实时数据，统计仍可读取。 */
static void UiImuRefresh(void)
{
  static const char * const names[IMULAB_GROUPS+1U] = {
    "Accel (mg)", "Gyro (deg/s)", "Corrected (deg/s)", "System (deg)",
    "Accel tilt (deg)", "Gyro only (deg)", "Fusion (deg)", "Turns (deg)"
  };
  static const char * const phases[] = {"Idle", "Waiting", "Running", "Done", "PARTIAL"};
  uint8_t group = s_imu_group < IMULAB_GROUPS ? s_imu_group : IMULAB_CORR;
  uint8_t ready = (uint8_t)(App_CopyImuLab(group, &s_imu_lab, s_last_tick_ms) == PX4LITE_OK);
  const char *hint;
  s_content_pending = 0U;
  s_details_due_ms = s_last_tick_ms + 200U;
  s_row_written = 0U;
  if (!ready) {
    if (s_imu_view == UI_IMU_RECORDS) {
      uint8_t row;
      for (row = 2U; row < 2U + UI_RECORD_ROWS; ++row) { UiImuRecordCells(row, 0); }
      s_record_rendered = 255U;
    }
    UiText(s_page_info, "Measurement unavailable");
    UiRowsFinish(8U, "");
    UiImuButtons(0U);
    return;
  }
  if (s_imu_view >= UI_IMU_RECORDS) {
    UiImuRecords();
    UiText(s_page_info, s_page_info_text);
    UiRowsFinish(8U, "");
    UiImuButtons(1U);
    return;
  }
  if (s_imu_view == UI_IMU_STATS) {
    (void)UiFormat(s_page_info_text, sizeof(s_page_info_text), "Statistics %u/8   %s", (unsigned int)s_imu_group+1U,
                   names[s_imu_group]);
    UiImuStats();
  } else {
    (void)UiFormat(s_page_info_text, sizeof(s_page_info_text), "%s   /   %s   /   ZERO excluded",
                   s_imu_view == UI_IMU_DATA ? "Sensor Data" : "Attitude", s_imu_lab.held ? "HOLD" : "Live");
    UiImuFrame(&s_imu_lab.frame);
  }
  UiText(s_page_info, s_page_info_text);
  if (s_imu_lab.latch_pending || s_imu_lab.phase == IMULAB_WAIT) {
    (void)UiFormat(s_row_text[0], UI_ROW_TEXT_LEN, "%s in %.1f s   /   %s",
                   s_imu_lab.latch_pending ? "Hold" : "Start", (double)s_imu_lab.remaining_ms/1000.0,
                   s_imu_lab.latch_pending ? "Live cancels hold" : "Stop cancels start");
  } else {
    (void)UiFormat(s_row_text[0], UI_ROW_TEXT_LEN, "%s%s    %lu.%03lu s    /    %lu samples    /    Delay %u s",
                   s_imu_lab.phase <= IMULAB_PARTIAL ? phases[s_imu_lab.phase] : "N/A",
                   s_imu_lab.partial && s_imu_lab.phase != IMULAB_PARTIAL ? " / gaps" : "",
                   (unsigned long)(s_imu_lab.elapsed_ms / 1000U), (unsigned long)(s_imu_lab.elapsed_ms % 1000U),
                   (unsigned long)s_imu_lab.count, (unsigned int)s_imu_delays[s_imu_delay_index]);
  }
  if ((int32_t)(s_imu_notice_until_ms - s_last_tick_ms) > 0 && s_imu_notice != PX4LITE_OK) {
    hint = s_imu_notice == PX4LITE_BUSY ? "Busy. Retry the request." : "Request rejected. Check the IMU.";
  } else if (s_imu_lab.pending) { hint = "Request queued"; }
  else if (s_imu_view == UI_IMU_STATS && s_imu_lab.phase == IMULAB_PARTIAL &&
           s_imu_lab.end_reason != IMULAB_END_NONE) {
    switch (s_imu_lab.end_reason) {
      case IMULAB_END_NO_START_SAMPLE: hint = "No valid sample at start."; break;
      case IMULAB_END_TIMEOUT: hint = "No valid IMU samples for over 200 ms."; break;
      case IMULAB_END_SOURCE_RESET: hint = "IMU stopped or restarted."; break;
      case IMULAB_END_BIAS_CHANGED: hint = "Bias changed. Start a new measurement."; break;
      case IMULAB_END_SAMPLE_LIMIT: hint = "Sample limit reached."; break;
      default: hint = "Measurement ended early."; break;
    }
  } else if (s_imu_view == UI_IMU_STATS && s_imu_lab.gap_count != 0U) {
    (void)UiFormat(s_row_text[7], UI_ROW_TEXT_LEN, "Gaps %lu / max interval %u ms / turns may be incomplete",
                   (unsigned long)s_imu_lab.gap_count, (unsigned int)s_imu_lab.max_interval_ms);
    hint = NULL;
  }
  else if (s_imu_lab.result == PX4LITE_BUSY) { hint = "Busy. Stop measuring or switch to Live."; }
  else if (s_imu_lab.result == PX4LITE_STALE || s_imu_lab.result == PX4LITE_NOT_READY) {
    hint = "Sample unavailable. Check the sensor before retrying.";
  } else if (s_imu_lab.result != PX4LITE_OK && s_imu_lab.result != PX4LITE_IDLE) { hint = "Request failed."; }
  else if (s_imu_view == UI_IMU_STATS) { hint = "Start resets statistics and comparison angles. Hold affects only the readings."; }
  else if (s_imu_lab.held) { hint = "Live releases the snapshot. Statistics run independently."; }
  else if (s_imu_view == UI_IMU_ANGLES) { hint = "Init and tau reset comparison angles only. Default tau 490 ms."; }
  else { hint = "Delay applies to Hold and Start. Live cancels a pending hold."; }
  if (hint) { (void)UiFormat(s_row_text[7], UI_ROW_TEXT_LEN, "%s", hint); }
  UiRowsFinish(8U, "");
  UiImuButtons(1U);
}

/** @brief 三个固定数值列与行号、时间列对齐；仅绑定现有标签池和行缓冲。 */
static void UiImuRecordLayout(void)
{
  uint8_t row, col;
  if (s_imu_view == UI_IMU_RECORDS) {
    s_record_rendered = 255U;
    s_record_first_cell = s_label_used;
    for (row = 1U; row <= UI_RECORD_ROWS+1U; row++) {
      for (col = 0U; col < 3U; col++) {
        (void)UiLabel("", (lv_coord_t)(269 + col*172), (lv_coord_t)(UI_IMU_ROW_TOP + row*UI_IMU_ROW_STEP), 158,
                      &lv_font_montserrat_14, row == 1U ? UI_COLOR_MUTED : UI_COLOR_TEXT);
      }
    }
    (void)UiButton("Capture now", 453, 68, 157, 40, UI_ACTION_IMU_TOOL, UI_IMU_SAVE_ONE, 0x214C36);
    (void)UiButton("Setup", 620, 68, 157, 40, UI_ACTION_IMU_VIEW, UI_IMU_SETUP, 0x173749);
    (void)UiButton("Field >", 24, UI_OPERATION_ACTION_Y, 144, UI_OPERATION_ACTION_HEIGHT, UI_ACTION_IMU_TOOL, UI_IMU_FIELD, 0x173749);
    (void)UiButton("< Page", 176, UI_OPERATION_ACTION_Y, 144, UI_OPERATION_ACTION_HEIGHT, UI_ACTION_IMU_TOOL, UI_IMU_PREV_PAGE, 0x173749);
    (void)UiButton("Page >", 328, UI_OPERATION_ACTION_Y, 144, UI_OPERATION_ACTION_HEIGHT, UI_ACTION_IMU_TOOL, UI_IMU_NEXT_PAGE, 0x173749);
    (void)UiButton("Select >", 480, UI_OPERATION_ACTION_Y, 144, UI_OPERATION_ACTION_HEIGHT, UI_ACTION_IMU_TOOL, UI_IMU_SELECT, 0x173749);
    (void)UiButton("Open", 632, UI_OPERATION_ACTION_Y, 144, UI_OPERATION_ACTION_HEIGHT, UI_ACTION_IMU_VIEW, UI_IMU_REVIEW, 0x173749);
  } else if (s_imu_view == UI_IMU_SETUP) {
    (void)UiButton("< Table", 453, 68, 157, 40, UI_ACTION_IMU_VIEW, UI_IMU_RECORDS, 0x173749);
    (void)UiButton("Clear...", 620, 68, 157, 40, UI_ACTION_IMU_VIEW, UI_IMU_CONFIRM, 0x173749);
    (void)UiButton(s_imu_delay_text[s_record_delay], 24, UI_OPERATION_ACTION_Y, 144, UI_OPERATION_ACTION_HEIGHT, UI_ACTION_IMU_TOOL, UI_IMU_REC_DELAY, 0x173749);
    (void)UiButton(s_record_gap_labels[s_record_interval], 176, UI_OPERATION_ACTION_Y, 144, UI_OPERATION_ACTION_HEIGHT, UI_ACTION_IMU_TOOL, UI_IMU_INTERVAL, 0x173749);
    (void)UiButton(s_record_count_labels[s_record_samples-1U], 328, UI_OPERATION_ACTION_Y, 144, UI_OPERATION_ACTION_HEIGHT, UI_ACTION_IMU_TOOL, UI_IMU_SAMPLES, 0x173749);
    (void)UiButton("Capture", 480, UI_OPERATION_ACTION_Y, 144, UI_OPERATION_ACTION_HEIGHT, UI_ACTION_IMU_TOOL, IMULAB_RECORD, 0x214C36);
    (void)UiButton("Stop", 632, UI_OPERATION_ACTION_Y, 144, UI_OPERATION_ACTION_HEIGHT, UI_ACTION_IMU_TOOL, IMULAB_RECORD_STOP, 0x782538);
  } else if (s_imu_view == UI_IMU_CONFIRM) {
    (void)UiButton("Cancel", 24, UI_OPERATION_ACTION_Y, 368, UI_OPERATION_ACTION_HEIGHT, UI_ACTION_IMU_VIEW, UI_IMU_SETUP, 0x173749);
    (void)UiButton("Delete records", 408, UI_OPERATION_ACTION_Y, 368, UI_OPERATION_ACTION_HEIGHT, UI_ACTION_IMU_TOOL, IMULAB_RECORD_CLEAR, 0x782538);
  } else {
    (void)UiButton("< Table", 453, 68, 157, 40, UI_ACTION_IMU_VIEW, UI_IMU_RECORDS, 0x173749);
    (void)UiButton(s_imu_view == UI_IMU_REVIEW ? "Attitude" : "Sensor Data", 620, 68, 157, 40, UI_ACTION_IMU_VIEW,
                   s_imu_view == UI_IMU_REVIEW ? UI_IMU_REVIEW_ANGLES : UI_IMU_REVIEW, 0x173749);
    (void)UiButton("< Previous", 24, UI_OPERATION_ACTION_Y, 368, UI_OPERATION_ACTION_HEIGHT, UI_ACTION_IMU_TOOL, UI_IMU_PREV, 0x173749);
    (void)UiButton("Next >", 408, UI_OPERATION_ACTION_Y, 368, UI_OPERATION_ACTION_HEIGHT, UI_ACTION_IMU_TOOL, UI_IMU_NEXT, 0x173749);
  }
}

/** @brief 复用详情页面板和页头控制，八行读数与底部操作栏留出独立空间。 */
static void UiImuLayout(void)
{
  uint8_t i;
  s_imu_disabled = 0U;
  s_page_info = UiLabel("", 24, 78, 421, &lv_font_montserrat_16, UI_COLOR_ACCENT);
  for (i = 0U; i < 8U; i++) {
    uint8_t column = (uint8_t)(s_imu_view == UI_IMU_RECORDS && i >= 1U && i <= UI_RECORD_ROWS+1U);
    s_row_labels[i] = UiLabel("", 24, (lv_coord_t)(UI_IMU_ROW_TOP + i * UI_IMU_ROW_STEP), column ? 238 : 752, &lv_font_montserrat_14,
                             i == 7U ? UI_COLOR_WARN : (i == 0U ? UI_COLOR_ACCENT : UI_COLOR_TEXT));
  }
  if (s_imu_view >= UI_IMU_RECORDS) { UiImuRecordLayout(); UiImuRefresh(); return; }
  (void)UiButton(s_imu_view == UI_IMU_DATA ? "Attitude" : "Sensor Data", 453, 68, 157, 40, UI_ACTION_IMU_VIEW,
                 s_imu_view == UI_IMU_DATA ? UI_IMU_ANGLES : UI_IMU_DATA, 0x173749);
  (void)UiButton(s_imu_view == UI_IMU_STATS ? "Attitude" : "Statistics", 620, 68, 157, 40, UI_ACTION_IMU_VIEW,
                 s_imu_view == UI_IMU_STATS ? UI_IMU_ANGLES : UI_IMU_STATS, 0x173749);
  if (s_imu_view == UI_IMU_STATS) {
    (void)UiButton("Group >", 24, UI_OPERATION_ACTION_Y, 144, UI_OPERATION_ACTION_HEIGHT, UI_ACTION_IMU_TOOL, UI_IMU_GROUP, 0x173749);
    (void)UiButton(s_imu_time_text[s_imu_time_index], 176, UI_OPERATION_ACTION_Y, 144, UI_OPERATION_ACTION_HEIGHT, UI_ACTION_IMU_TOOL, UI_IMU_TIME, 0x173749);
    (void)UiButton("Start", 328, UI_OPERATION_ACTION_Y, 144, UI_OPERATION_ACTION_HEIGHT, UI_ACTION_IMU_TOOL, IMULAB_START, 0x214C36);
    (void)UiButton("Stop", 480, UI_OPERATION_ACTION_Y, 144, UI_OPERATION_ACTION_HEIGHT, UI_ACTION_IMU_TOOL, IMULAB_STOP, 0x782538);
    (void)UiButton("Clear", 632, UI_OPERATION_ACTION_Y, 144, UI_OPERATION_ACTION_HEIGHT, UI_ACTION_IMU_TOOL, IMULAB_CLEAR, 0x173749);
  } else {
    (void)UiButton("Hold", 24, UI_OPERATION_ACTION_Y, 144, UI_OPERATION_ACTION_HEIGHT, UI_ACTION_IMU_TOOL, IMULAB_LATCH, 0x214C36);
    (void)UiButton("Live", 176, UI_OPERATION_ACTION_Y, 144, UI_OPERATION_ACTION_HEIGHT, UI_ACTION_IMU_TOOL, IMULAB_LIVE, 0x173749);
    if (s_imu_view == UI_IMU_ANGLES) {
      (void)UiButton("Init", 328, UI_OPERATION_ACTION_Y, 144, UI_OPERATION_ACTION_HEIGHT, UI_ACTION_IMU_TOOL, IMULAB_INIT, 0x173749);
      (void)UiButton("Tau >", 480, UI_OPERATION_ACTION_Y, 144, UI_OPERATION_ACTION_HEIGHT, UI_ACTION_IMU_TOOL, IMULAB_TAU, 0x173749);
      (void)UiButton("Default", 632, UI_OPERATION_ACTION_Y, 144, UI_OPERATION_ACTION_HEIGHT, UI_ACTION_IMU_TOOL, UI_IMU_DEFAULT, 0x173749);
    } else {
      (void)UiButton(s_imu_delay_text[s_imu_delay_index], 328, UI_OPERATION_ACTION_Y, 144, UI_OPERATION_ACTION_HEIGHT, UI_ACTION_IMU_TOOL, UI_IMU_DELAY, 0x173749);
      (void)UiButton("Bias N/A", 480, UI_OPERATION_ACTION_Y, 144, UI_OPERATION_ACTION_HEIGHT, UI_ACTION_ATTITUDE, PX4LITE_ATTITUDE_ACTION_MODE, 0x173749);
      (void)UiButton("IMU Records", 632, UI_OPERATION_ACTION_Y, 144, UI_OPERATION_ACTION_HEIGHT, UI_ACTION_IMU_VIEW, UI_IMU_RECORDS, 0x173749);
    }
  }
  UiImuRefresh();
}

/** @brief 二级数据详情共用标签池；逐路步进保留0..100%和Control保护。 */
static void Display_LvglLayoutDetails(void)
{
  uint8_t i;
  UiPanel(0U, 8, 62, 784, UI_OPERATION_PANEL_HEIGHT);
  if (s_details_kind == UI_DETAILS_IMU && s_imu_view != UI_IMU_CLOSED) { UiImuLayout(); return; }
  s_page_info = UiLabel("", 24, 73, 472, &lv_font_montserrat_14, UI_COLOR_ACCENT);
  (void)UiButton("Next data", 648, 67, 132, 38, UI_ACTION_DETAILS_NEXT, 0, 0x173749);
  if (s_details_kind != UI_DETAILS_MOTOR) {
    if (s_details_kind == UI_DETAILS_IMU) {
      (void)UiButton("Measurement", 26, UI_OPERATION_ACTION_Y, 164, UI_OPERATION_ACTION_HEIGHT, UI_ACTION_IMU_VIEW, UI_IMU_DATA, 0x214C36);
    }
    (void)UiButton("Serial >",504,67,132,38,UI_ACTION_PAGE,DISPLAY_HMI_PAGE_SERIAL,0x173749);
#if BUSINESS_ENABLE_LOCAL_OBSERVATION
    (void)UiButton("Observe >",504, UI_OPERATION_ACTION_Y,132,UI_OPERATION_ACTION_HEIGHT,UI_ACTION_PAGE,DISPLAY_HMI_PAGE_OBSERVE,0x173749);
#endif
    (void)UiButton("Record >",648, UI_OPERATION_ACTION_Y,132,UI_OPERATION_ACTION_HEIGHT,UI_ACTION_PAGE,DISPLAY_HMI_PAGE_RECORD,0x173749);
  }
  for (i = 0U; i < 6U; i++) { s_row_labels[i] = UiLabel("", 26, (lv_coord_t)(113 + i * 42), 748, &lv_font_montserrat_14, UI_COLOR_TEXT); }
  if (s_details_kind == UI_DETAILS_MOTOR) {
    (void)UiButton("Attitude Sim >", 292, 67, 158, 38, UI_ACTION_PAGE, DISPLAY_HMI_PAGE_ATTITUDE_SIM, 0x173749);
    (void)UiButton(s_motor_held != 0U ? "Live" : "Hold", 467, 67, 160, 38, UI_ACTION_MOTOR_HOLD, 0, 0x214C36);
    (void)UiButton("Next motor", 24, UI_OPERATION_ACTION_Y, 150, UI_OPERATION_ACTION_HEIGHT, UI_ACTION_MOTOR_CHANNEL, 0, 0x173749);
    (void)UiButton("-1%", 190, UI_OPERATION_ACTION_Y, 110, UI_OPERATION_ACTION_HEIGHT, UI_ACTION_MOTOR_STEP, 0, 0x173749);
    (void)UiButton("+1%", 316, UI_OPERATION_ACTION_Y, 110, UI_OPERATION_ACTION_HEIGHT, UI_ACTION_MOTOR_STEP, 1, 0x173749);
    (void)UiButton("E-Stop", 638, UI_OPERATION_ACTION_Y, 140, UI_OPERATION_ACTION_HEIGHT, UI_ACTION_ESTOP, 0, 0x782538);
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
    { App_AttitudeStatus_t status; if (App_CopyAttitudeStatus(&status) == PX4LITE_OK) {
      (void)UiFormat(s_row_text[4], UI_ROW_TEXT_LEN, "Action %u / phase %u / progress %u%% / reason %u", (unsigned int)status.action, (unsigned int)status.phase, (unsigned int)status.progress, (unsigned int)status.reason);
      (void)UiFormat(s_row_text[5], UI_ROW_TEXT_LEN, "Bias %s / %s / display reference %s / %s", status.bias_valid ? "set" : "none", UiBiasName(status.bias_mode), status.reference_active ? "set" : "none", s_control_feedback);
    } }
  } else if (s_details_kind == UI_DETAILS_GNSS) {
    Display_LvglFormatGnssDetails(now);
  } else if (s_details_kind == UI_DETAILS_POWER) {
    (void)App_CopyEnvironment(&data.env, now);
    if ((data.env.valid_mask & APP_ENV_VALID_PRESSURE_TEMPERATURE) != 0U) { (void)UiFormat(s_row_text[0], UI_ROW_TEXT_LEN, "Pressure %.1fPa / temperature %.2fC / age %lums", (double)data.env.pressure_pa, (double)data.env.temperature_c, (unsigned long)(now-data.env.environment_measurement_ms)); }
    if ((data.env.valid_mask & APP_ENV_VALID_HUMIDITY) != 0U) { (void)UiFormat(s_row_text[1], UI_ROW_TEXT_LEN, "Humidity %.1f%%", (double)data.env.relative_humidity_pct); }
    Display_LvglFormatSupplyDetails(&data.env, now);
    (void)UiFormat(s_row_text[5], UI_ROW_TEXT_LEN, "Input supply");
  } else {
    Px4Lite_Result_t result = PX4LITE_OK;
    if (s_motor_held != 0U) { data.motor = s_motor_hold; }
    else { result = App_CopyMotor(&data.motor, now); }
    if (result == PX4LITE_OK) {
      const Px4Lite_MotorAttitude_t *a = &data.motor.attitude;
      (void)UiFormat(s_row_text[0], UI_ROW_TEXT_LEN, "%s #%lu / %s%s / Motor %u selected / state %u",
        s_motor_held ? "HELD" : "Live", (unsigned long)data.motor.header.sequence,
        data.motor.control_mode ? "Assist" : "Direct",
        data.motor.control_mode && !a->assist_applied ? " (inactive)" : "",
        (unsigned int)s_motor_selected+1U, (unsigned int)data.motor.operation_state);
      for (i = 0U; i < 4U; i++) { (void)UiFormat(s_row_text[1U+i], UI_ROW_TEXT_LEN, "Motor %u / Target %u%% / Output %u%% / PWM %uus", (unsigned int)i+1U, (unsigned int)data.motor.base_percent[i], (unsigned int)data.motor.duty_percent[i], (unsigned int)data.motor.pulse_us[i]); }
      if (a->valid) {
        (void)UiFormat(s_row_text[5], UI_ROW_TEXT_LEN, "deg / deg/s:  Roll %+.2f / %+.2f   Pitch %+.2f / %+.2f   Yaw %+.2f / %+.2f",
          a->angle_cdeg[0]/100.0, a->rate_cdeg_s[0]/100.0, a->angle_cdeg[1]/100.0, a->rate_cdeg_s[1]/100.0,
          a->angle_cdeg[2]/100.0, a->rate_cdeg_s[2]/100.0);
      } else { (void)UiFormat(s_row_text[5], UI_ROW_TEXT_LEN, "Attitude unavailable in this frame"); }
    } else { (void)UiFormat(s_row_text[0], UI_ROW_TEXT_LEN, "No fresh motor output"); }
  }
  UiRowsFinish(6U, "N/A");
}

/** @brief 显示可组合的设置和当前运行结果；不在渲染路径计算模型。 */
static void Display_LvglUpdateAttitudeSim(void)
{
  const App_AttitudeSimResult_t *r = App_AttitudeSimResult();
  const uint8_t running = (uint8_t)(r->status == APP_SIM_RUNNING);
  static const char *const statuses[] = {"Ready", "Running", "Done"};
  uint8_t i;

  s_content_pending = 0U;
  s_secondary_due_ms = s_last_tick_ms + 200U;
  s_sim_rendered_status = r->status;
  for (i = 0U; i < s_button_used; i++) {
    UiButton_t *b = &s_buttons[i];
    if (b->action != UI_ACTION_ATTITUDE_SIM || b->argument == UI_SIM_RESET) { continue; }
    if (running) { lv_obj_add_state(b->obj, LV_STATE_DISABLED); }
    else { lv_obj_clear_state(b->obj, LV_STATE_DISABLED); }
    switch (b->argument) {
      case UI_SIM_CONTROLLER:
        (void)UiFormat(s_sim_option_text[b->argument], sizeof(s_sim_option_text[0]), "Control %s >", s_sim_controllers[s_sim_config.controller]); break;
      case UI_SIM_DISTURBANCE:
        (void)UiFormat(s_sim_option_text[b->argument], sizeof(s_sim_option_text[0]), "Disturbance %s >", s_sim_disturbances[s_sim_config.disturbance]); break;
      case UI_SIM_LIMIT:
        (void)UiFormat(s_sim_option_text[b->argument], sizeof(s_sim_option_text[0]), "Limit %u%% >", (unsigned int)s_sim_config.limit_percent); break;
      case UI_SIM_BIAS:
        (void)UiFormat(s_sim_option_text[b->argument], sizeof(s_sim_option_text[0]), "Bias %+d deg >", (int)s_sim_config.bias_deg); break;
      default: continue;
    }
    UiText(b->label, s_sim_option_text[b->argument]);
  }

  s_row_written = 0U;
  (void)UiFormat(s_page_info_text, sizeof(s_page_info_text), "%s   /   %.2f s simulated",
    statuses[r->status], (double)r->elapsed_ms / 1000.0);
  UiText(s_page_info, s_page_info_text);
  if (r->status == APP_SIM_IDLE) {
    (void)UiFormat(s_row_text[0], UI_ROW_TEXT_LEN, "Choose settings and press Start.");
  } else {
    (void)UiFormat(s_row_text[0], UI_ROW_TEXT_LEN, "Run: %s / %s / limit %u%% / bias %+d deg",
      s_sim_controllers[r->config.controller], s_sim_disturbances[r->config.disturbance],
      (unsigned int)r->config.limit_percent, (int)r->config.bias_deg);
    (void)UiFormat(s_row_text[1], UI_ROW_TEXT_LEN, "Target 0.00 deg    True %+.2f    Feedback %+.2f    Rate %+.2f deg/s",
      (double)r->actual_deg, (double)r->feedback_deg, (double)r->rate_dps);
    (void)UiFormat(s_row_text[2], UI_ROW_TEXT_LEN, "True angle    Min %+.2f    Max %+.2f    Reverse peak %+.2f deg",
      (double)r->min_deg, (double)r->max_deg, (double)r->reverse_peak_deg);
    if (running) { (void)UiFormat(s_row_text[3], UI_ROW_TEXT_LEN, "Settling: measuring"); }
    else if (r->recovered) { (void)UiFormat(s_row_text[3], UI_ROW_TEXT_LEN, "Settling: %.2f s (within 0.40 deg)", (double)r->recovery_ms/1000.0); }
    else { (void)UiFormat(s_row_text[3], UI_ROW_TEXT_LEN, "Settling: not settled (within 0.40 deg)"); }
    (void)UiFormat(s_row_text[4], UI_ROW_TEXT_LEN, "Peak request %+.2f%%    Applied then %+.2f%%    Now %+.2f / %+.2f%%",
      (double)r->peak_request_percent, (double)r->paired_applied_percent,
      (double)r->requested_percent, (double)r->applied_percent);
    if (r->limited_ms != 0U) {
      (void)UiFormat(s_row_text[5], UI_ROW_TEXT_LEN, "First limit %.2f to %.2f s    Total %.2f s",
        (double)r->limit_first_ms/1000.0, (double)r->limit_end_ms/1000.0, (double)r->limited_ms/1000.0);
    } else { (void)UiFormat(s_row_text[5], UI_ROW_TEXT_LEN, "No output limiting"); }
  }
  UiRowsFinish(6U, "");
}

/** @brief 复用固定控件池，四个设置独立选择。 */
static void Display_LvglLayoutAttitudeSim(void)
{
  uint8_t i;
  UiPanel(0U, 8, 62, 784, UI_OPERATION_PANEL_HEIGHT);
  s_page_info = UiLabel("", 24, 73, 748, &lv_font_montserrat_16, UI_COLOR_ACCENT);
  for (i = 0U; i < 4U; i++) {
    (void)UiButton("", (lv_coord_t)(24 + 190*i), 100, 180, 39, UI_ACTION_ATTITUDE_SIM, i, 0x173749);
  }
  for (i = 0U; i < 6U; i++) {
    s_row_labels[i] = UiLabel("", 24, (lv_coord_t)(146 + 32*i), 752, &lv_font_montserrat_16, UI_COLOR_TEXT);
  }
  (void)UiButton("Start", 24, UI_OPERATION_ACTION_Y, 150, UI_OPERATION_ACTION_HEIGHT, UI_ACTION_ATTITUDE_SIM, UI_SIM_START, 0x214C36);
  (void)UiButton("Reset", 186, UI_OPERATION_ACTION_Y, 150, UI_OPERATION_ACTION_HEIGHT, UI_ACTION_ATTITUDE_SIM, UI_SIM_RESET, 0x173749);
  Display_LvglUpdateAttitudeSim();
}

/** @brief 校准显示只反映实际状态，四路共用一个手动端点选择滑条。 */
static void Display_LvglUpdateEscCalibration(void)
{
  static const char *const phase_names[] = {"Ready", "Checking battery off", "High PWM", "Low PWM", "Sequence ended", "Canceled"};
  static const char *const reasons[] = {"", "Battery connected. Disconnect it first.", "No fresh battery-off reading.",
    "Battery reading or voltage invalid.", "Timed out. Disconnect the motor battery.", "Stopped by user.", "PWM error. Disconnect the motor battery now.",
    "Connect window timed out. Restart with battery off."};
  Px4Lite_EscCalStatus_t st;
  uint8_t i, ready, finish;
  Px4Lite_Result_t result = App_CopyEscCalibration(&st);

  s_secondary_due_ms = s_last_tick_ms + 150U;
  s_content_pending = 0U;
  s_row_written = 0U;
  if (result != PX4LITE_OK) { memset(&st, 0, sizeof(st)); }
  if (st.phase == PX4LITE_ESC_CAL_ABORTED && s_esc_cal_page_phase != st.phase) {
    s_esc_cal_touched = 0U;
    s_esc_cal_percent = 0U;
    s_esc_cal_frame_due_ms = s_last_tick_ms;
  }
  s_esc_cal_page_phase = st.phase;
  ready = (uint8_t)(result == PX4LITE_OK && !st.signal_stopped && (st.phase == PX4LITE_ESC_CAL_IDLE ||
      st.phase == PX4LITE_ESC_CAL_ABORTED || st.phase == PX4LITE_ESC_CAL_FINISHED));
  finish = (uint8_t)(st.phase == PX4LITE_ESC_CAL_LOW && st.power_seen && st.power_off && !st.power_pending);
  for (i = 0U; i < s_button_used; i++) {
    UiButton_t *b = &s_buttons[i];
    if (b->action != UI_ACTION_ESC_CAL) { continue; }
    if ((b->argument == PX4LITE_ESC_HIGH && !(ready && !s_esc_cal_touched && s_esc_cal_percent == 100U)) ||
        (b->argument == PX4LITE_ESC_LOW && st.phase != PX4LITE_ESC_CAL_HIGH) ||
        (b->argument == PX4LITE_ESC_FINISH && !finish)) { lv_obj_add_state(b->obj, LV_STATE_DISABLED); }
    else { lv_obj_clear_state(b->obj, LV_STATE_DISABLED); }
  }
  if (ready || st.phase == PX4LITE_ESC_CAL_HIGH) { lv_obj_clear_state(s_esc_cal_track, LV_STATE_DISABLED); }
  else { lv_obj_add_state(s_esc_cal_track, LV_STATE_DISABLED); }
  if (result != PX4LITE_OK) {
    UiText(s_page_info, "ESC Calibration unavailable");
  } else {
    (void)UiFormat(s_page_info_text, sizeof(s_page_info_text), "%s / Motor battery: %s",
      phase_names[st.phase], st.power_off ? "Off confirmed" : "Off not confirmed");
    UiText(s_page_info, s_page_info_text);
    (void)UiFormat(s_row_text[0], UI_ROW_TEXT_LEN, "PWM Min %u us    PWM Max %u us",
      (unsigned)st.min_us, (unsigned)st.max_us);
    if (st.signal_stopped) { (void)UiFormat(s_row_text[1], UI_ROW_TEXT_LEN, "PWM off on Motors 1-4"); }
    else if (st.output_us != 0U) {
      (void)UiFormat(s_row_text[1], UI_ROW_TEXT_LEN, "Sent to Motors 1-4: %u us", (unsigned)st.output_us);
    } else { (void)UiFormat(s_row_text[1], UI_ROW_TEXT_LEN, "Sent to Motors 1-4: N/A"); }
    switch (st.phase) {
      case PX4LITE_ESC_CAL_CHECK_OFF:
        (void)UiFormat(s_row_text[2], UI_ROW_TEXT_LEN, "Keep the motor battery disconnected until High PWM."); break;
      case PX4LITE_ESC_CAL_HIGH:
        (void)UiFormat(s_row_text[2], UI_ROW_TEXT_LEN, "%s", st.power_seen ?
          "On two short beeps, press Set Low." : "Connect motor battery. On two short beeps, press Set Low.");
        (void)UiFormat(s_row_text[3], UI_ROW_TEXT_LEN, "%s: %u s",
          st.power_seen ? "High PWM time left" : "Time to connect", (unsigned)st.remaining_high_s);
        break;
      case PX4LITE_ESC_CAL_LOW:
        (void)UiFormat(s_row_text[2], UI_ROW_TEXT_LEN, "%s", st.power_seen ?
          "Confirm ESC response, disconnect motor battery, then Finish." : "Keep low. Waiting for a valid powered reading."); break;
      case PX4LITE_ESC_CAL_FINISHED:
        (void)UiFormat(s_row_text[2], UI_ROW_TEXT_LEN, "Reconnect normally and verify at low throttle."); break;
      case PX4LITE_ESC_CAL_ABORTED:
        (void)UiFormat(s_row_text[2], UI_ROW_TEXT_LEN, "%s", reasons[st.reason]); break;
      default:
        (void)UiFormat(s_row_text[2], UI_ROW_TEXT_LEN, "No props. Lock motors and disconnect the motor battery."); break;
    }
    if (st.signal_stopped) {
      (void)UiFormat(s_row_text[3], UI_ROW_TEXT_LEN, "Disconnect motor battery before retrying.");
    }
    if (s_esc_cal_request != PX4LITE_OK) {
      (void)UiFormat(s_row_text[3], UI_ROW_TEXT_LEN, "Request unavailable. Check the lock and stage.");
    }
  }
  UiRowsFinish(4U, "");
  UiEscCalPreview(s_last_tick_ms);
}

/** @brief 使用独立轨道和固定按钮池，急停始终有本页入口。 */
static void Display_LvglLayoutEscCalibration(void)
{
  unsigned i;
  UiPanel(0U, 8, 62, 784, UI_OPERATION_PANEL_HEIGHT);
  s_page_info = UiLabel("", 24, 75, 748, &lv_font_montserrat_16, UI_COLOR_ACCENT);
  for (i = 0U; i < 4U; i++) {
    s_row_labels[i] = UiLabel("", 24, (lv_coord_t)(111 + i*35), 750, &lv_font_montserrat_16, UI_COLOR_TEXT);
  }
  s_esc_cal_preview_label = UiLabel("", 686, 247, 100, &lv_font_montserrat_16, UI_COLOR_TEXT);
  s_esc_cal_preview_pending = 1U;
  s_esc_cal_draw_percent = s_esc_cal_percent;
  s_esc_cal_frame_due_ms = s_last_tick_ms;
  lv_obj_set_pos(s_esc_cal_track, UI_ESC_TRACK_X, UI_ESC_TRACK_Y);
  lv_obj_set_size(s_esc_cal_track, UI_ESC_TRACK_WIDTH, UI_ESC_TRACK_HEIGHT);
  LvPortDisp_SetEscTrackArea(UI_ESC_TRACK_X, UI_ESC_TRACK_Y, UI_ESC_TRACK_WIDTH, UI_ESC_TRACK_HEIGHT);
  lv_obj_clear_flag(s_esc_cal_track, LV_OBJ_FLAG_HIDDEN);
  (void)UiButton("Send High", 24, UI_OPERATION_ACTION_Y, 140, UI_OPERATION_ACTION_HEIGHT, UI_ACTION_ESC_CAL, PX4LITE_ESC_HIGH, 0x214C36);
  (void)UiButton("Set Low", 176, UI_OPERATION_ACTION_Y, 140, UI_OPERATION_ACTION_HEIGHT, UI_ACTION_ESC_CAL, PX4LITE_ESC_LOW, 0x214C36);
  (void)UiButton("Finish", 328, UI_OPERATION_ACTION_Y, 140, UI_OPERATION_ACTION_HEIGHT, UI_ACTION_ESC_CAL, PX4LITE_ESC_FINISH, 0x173749);
  (void)UiButton("Cancel", 480, UI_OPERATION_ACTION_Y, 140, UI_OPERATION_ACTION_HEIGHT, UI_ACTION_ESC_CAL, PX4LITE_ESC_CANCEL, 0x173749);
  (void)UiButton("E-Stop", 632, UI_OPERATION_ACTION_Y, 144, UI_OPERATION_ACTION_HEIGHT, UI_ACTION_ESTOP, 0, 0x782538);
  Display_LvglUpdateEscCalibration();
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

/**
 * @brief 仅在发送页的统计和按钮之间显示常驻提示，保留 Stop、配置及底栏导航。
 * @details 通过已发布的读回判断，旧数值失效后不再显示旧功率。只在状态变化时重设按钮样式。
 */
static void UiLabUpdatePower(void)
{
  const Px4Lite_LoRaConfig_t *radio = &s_comm_state.radio;
  uint8_t blocked = (uint8_t)!Lora_TxPowerAllowed(radio->channel_known, radio->tx_power_dbm);
  uint8_t i;
  if (blocked && radio->channel_known && radio->tx_power_dbm > LORA_TX_MAX_DBM) {
    (void)UiFormat(s_row_text[4], UI_ROW_TEXT_LEN,
                   "TX BLOCKED (%u dBm). Please set TX power to %u dBm or less.",
                   (unsigned int)radio->tx_power_dbm, (unsigned int)LORA_TX_MAX_DBM);
  } else if (blocked) {
    (void)UiFormat(s_row_text[4], UI_ROW_TEXT_LEN, "TX BLOCKED. Waiting for a valid power reading.");
  } else if (s_comm_state.test.mode != PX4LITE_LAB_MODE_NORMAL) {
    blocked = 1U;
    (void)UiFormat(s_row_text[4], UI_ROW_TEXT_LEN, "Lab mode: %s. Select Normal in Lab to resume regular TX.",
                   s_comm_state.test.mode == PX4LITE_LAB_MODE_SILENT ? "Silent" : "Test");
  } else {
    (void)UiFormat(s_row_text[4], UI_ROW_TEXT_LEN, "%s", "");
  }
  UiText(s_row_labels[4], s_row_text[4]);
  if (blocked == s_comm_tx_blocked) { return; }
  s_comm_tx_blocked = blocked;
  for (i = 0U; i < s_button_used; ++i) {
    UiButton_t *button = &s_buttons[i];
    if (button->action != UI_ACTION_LAB_COMMAND ||
        (button->argument != PX4LITE_LAB_SEND && button->argument != PX4LITE_LAB_START)) { continue; }
    if (blocked) { lv_obj_add_state(button->obj, LV_STATE_DISABLED); }
    else { lv_obj_clear_state(button->obj, LV_STATE_DISABLED); }
    lv_obj_set_style_bg_color(button->obj, lv_color_hex(blocked ? 0x38424BU :
                              (button->argument == PX4LITE_LAB_START ? 0x214C36U : 0x173749U)), 0);
  }
}

/** @brief 专项运行和设置各占至多七个动态按钮，保留页头、底栏和告警摘要。 */
static void UiRadioLayout(void)
{
  uint8_t i;
  s_radio_disabled = 0U;
  s_page_info = UiLabel("", 26, 77, 412, &lv_font_montserrat_16, UI_COLOR_ACCENT);
  (void)UiButton("Experiment", 638, 68, 136, 40, UI_ACTION_RADIO_VIEW, UI_RADIO_CLOSED, 0x173749);
  if (s_radio_view == UI_RADIO_SETUP) {
    (void)UiButton("< Run", 486, 68, 140, 40, UI_ACTION_RADIO_VIEW, UI_RADIO_RUN, 0x214C36);
#if LORA_RADIO_T12S
    (void)UiButton("", 26, 120, 748, 48, UI_ACTION_RADIO_SETTING, UI_RADIO_TARGET, 0x173749);
#else
    (void)UiButton("", 26, 120, 366, 48, UI_ACTION_RADIO_SETTING, UI_RADIO_TARGET, 0x173749);
    (void)UiButton("", 406, 120, 368, 48, UI_ACTION_RADIO_SETTING, UI_RADIO_PROFILE, 0x173749);
#endif
    (void)UiButton("", 26, 181, 240, 46, UI_ACTION_RADIO_SETTING, UI_RADIO_LENGTH, 0x173749);
    (void)UiButton("", 280, 181, 240, 46, UI_ACTION_RADIO_SETTING, UI_RADIO_INTERVAL, 0x173749);
    (void)UiButton("", 534, 181, 240, 46, UI_ACTION_RADIO_SETTING, UI_RADIO_COUNT, 0x173749);
    s_row_labels[5] = UiLabel("", 26, 244, 748, &lv_font_montserrat_14, UI_COLOR_WARN);
    (void)UiLabel("Same channel only. Apply verifies the profile. Start sends one round.",
                  26, 280, 748, &lv_font_montserrat_14, UI_COLOR_MUTED);
  } else {
    (void)UiButton("Setup >", 486, 68, 140, 40, UI_ACTION_RADIO_VIEW, UI_RADIO_SETUP, 0x173749);
    for (i = 0U; i < 5U; i++) {
      s_row_labels[i] = UiLabel("", 26, (lv_coord_t)(116 + 28 * i), 748, &lv_font_montserrat_14,
                               i == 4U ? UI_COLOR_WARN : UI_COLOR_TEXT);
    }
    (void)UiButton("Apply", 26, 268, 140, 48, UI_ACTION_RADIO_COMMAND, PX4LITE_LAB_TEST_APPLY, 0x173749);
    (void)UiButton("Start", 178, 268, 140, 48, UI_ACTION_RADIO_COMMAND, PX4LITE_LAB_TEST_START, 0x214C36);
    (void)UiButton("Stop", 330, 268, 140, 48, UI_ACTION_RADIO_COMMAND, PX4LITE_LAB_TEST_STOP, 0x782538);
    (void)UiButton("Silent", 482, 268, 140, 48, UI_ACTION_RADIO_COMMAND, PX4LITE_LAB_SILENT, 0x173749);
    (void)UiButton("Normal", 634, 268, 140, 48, UI_ACTION_RADIO_COMMAND, PX4LITE_LAB_NORMAL, 0x173749);
  }
}

/** @brief 只改变受影响的按钮。设置草稿与读回分开显示，不因切换信道或切页写入设备。 */
static void UiRadioUpdateButtons(void)
{
  const Px4Lite_LabTest_t *test = &s_comm_state.test;
  uint8_t i;
  for (i = 0U; i < s_button_used; i++) {
    UiButton_t *button = &s_buttons[i];
    uint16_t bit = (uint16_t)(1U << i);
    uint8_t disabled = 0U;
    uint32_t color = 0x173749;
    if (button->action == UI_ACTION_RADIO_SETTING) {
      UiText(button->label, s_row_text[button->argument]);
      disabled = (uint8_t)(UiRadioLocked() &&
          (button->argument == UI_RADIO_LENGTH || button->argument == UI_RADIO_INTERVAL));
    } else if (button->action == UI_ACTION_RADIO_VIEW && button->argument == UI_RADIO_SETUP) {
      disabled = test->running;
    } else if (button->action == UI_ACTION_RADIO_COMMAND && button->argument == PX4LITE_LAB_TEST_START) {
      disabled = (uint8_t)!UiRadioCanStart();
      color = 0x214C36;
    } else if (button->action == UI_ACTION_RADIO_COMMAND && button->argument == PX4LITE_LAB_TEST_APPLY) {
      disabled = (uint8_t)(test->running || test->configuring || test->draining || s_comm_state.radio.busy);
    } else { continue; }
    if (!!(s_radio_disabled & bit) == !!disabled) { continue; }
    if (disabled) { s_radio_disabled |= bit; lv_obj_add_state(button->obj, LV_STATE_DISABLED); }
    else { s_radio_disabled &= (uint16_t)~bit; lv_obj_clear_state(button->obj, LV_STATE_DISABLED); }
    lv_obj_set_style_bg_color(button->obj, lv_color_hex(disabled ? 0x38424BU : color), 0);
  }
}

/** @brief 专项统计只使用当前轮的驱动受理数；无接收确认时不显示送达率。 */
static void UiRadioUpdate(void)
{
  const Px4Lite_LabTest_t *test = &s_comm_state.test;
  const Px4Lite_LoRaConfig_t *radio = &s_comm_state.radio;
  const char *mode = test->mode == PX4LITE_LAB_MODE_NORMAL ? "Normal" :
                     (test->mode == PX4LITE_LAB_MODE_SILENT ? "Silent" : "Test");
  const char *state = test->configuring ? "Verifying" : test->draining ? "Finishing" :
                      test->failed ? "Failed" : test->running ? "Running" : "Idle";
  const char *count = s_radio_counts[s_radio_count].label;
  uint8_t i;
  if (s_radio_view == UI_RADIO_SETUP) {
    (void)UiFormat(s_page_info_text, sizeof(s_page_info_text), "Lab setup / %s", mode);
    (void)UiFormat(s_row_text[0], UI_ROW_TEXT_LEN, "To: %s", s_radio_names[s_radio_target]);
#if !LORA_RADIO_T12S
    (void)UiFormat(s_row_text[1], UI_ROW_TEXT_LEN, "Profile: %s", s_radio_profiles[s_radio_profile]);
#endif
    (void)UiFormat(s_row_text[2], UI_ROW_TEXT_LEN, "Length: %u B", (unsigned int)s_radio_lengths[s_radio_length]);
    (void)UiFormat(s_row_text[3], UI_ROW_TEXT_LEN, "Interval: %lu s", (unsigned long)(s_comm_intervals[s_radio_interval] / 1000U));
    (void)UiFormat(s_row_text[4], UI_ROW_TEXT_LEN, "Count: %s", count);
    UiText(s_row_labels[5], UiRadioLocked() ? "Comparison locked to 96 B and 2 s. Match the receiver's air rate." :
           "Tap a setting to cycle. Use 96 B and 2 s for a baseline comparison.");
  } else {
    const char *hint;
    (void)UiFormat(s_page_info_text, sizeof(s_page_info_text), "Radio Lab / %s / %s", mode, state);
    (void)UiFormat(s_row_text[0], UI_ROW_TEXT_LEN, "Plan   %s   /   %s   /   %u B   /   %lu s   /   %s",
                   s_radio_names[s_radio_target], s_radio_profiles[s_radio_profile],
                   (unsigned int)s_radio_lengths[s_radio_length], (unsigned long)(s_comm_intervals[s_radio_interval] / 1000U), count);
    if (radio->channel_known && radio->tx_power_dbm) {
#if LORA_RADIO_T12S
      (void)UiFormat(s_row_text[1], UI_ROW_TEXT_LEN, "Actual   CH %u   /   %u dBm   /   Air %lu kbps   /   %s",
                     (unsigned int)radio->channel, (unsigned int)radio->tx_power_dbm,
                     (unsigned long)(radio->air_bps / 1000U), radio->fixed_transmission ? "Fixed" : "Transparent");
#else
      (void)UiFormat(s_row_text[1], UI_ROW_TEXT_LEN, "Actual   CH %u   /   %u dBm   /   Air %u.%u kbps   /   Packet %u B   /   LBT %s   /   %s",
                     (unsigned int)radio->channel, (unsigned int)radio->tx_power_dbm, (unsigned int)(radio->air_bps / 1000U),
                     (unsigned int)((radio->air_bps % 1000U) / 100U), (unsigned int)radio->packet_bytes,
                     radio->lbt_enabled ? "on" : "off", radio->fixed_transmission ? "Fixed" : "Transparent");
#endif
    } else { (void)UiFormat(s_row_text[1], UI_ROW_TEXT_LEN, "Actual   CH N/A   /   Power N/A   /   Radio settings unavailable"); }
    (void)UiFormat(s_row_text[2], UI_ROW_TEXT_LEN, "Verified profile   %s   /   Regular TX %s",
                   (test->verified && radio->channel_known && radio->fixed_verified && radio->test_profile < PX4LITE_LAB_PROFILE_COUNT) ?
                   s_radio_profiles[radio->test_profile] : "N/A", test->mode == PX4LITE_LAB_MODE_NORMAL ? "Normal" : "paused");
    if (test->round_id && test->count) {
      (void)UiFormat(s_row_text[3], UI_ROW_TEXT_LEN, "Round %lu   /   Queued %lu of %u   /   Errors %lu",
                     (unsigned long)test->round_id, (unsigned long)test->queued, (unsigned int)test->count, (unsigned long)test->errors);
    } else {
      (void)UiFormat(s_row_text[3], UI_ROW_TEXT_LEN, "Round %lu   /   Queued %lu   /   Errors %lu%s",
                     (unsigned long)test->round_id, (unsigned long)test->queued, (unsigned long)test->errors,
                     test->round_id ? "   /   Continuous" : "");
    }
    if (!radio->channel_known || !radio->tx_power_dbm) { hint = "TX blocked. Waiting for a valid power reading."; }
    else if (radio->tx_power_dbm > LORA_TX_MAX_DBM) { hint = "TX blocked. Radio power exceeds the configured limit."; }
    else if (!UiRadioClassChannel()) { hint = "TX blocked. Select a classroom channel in Config."; }
    else if (test->configuring || radio->busy) { hint = "Waiting for radio readback. Start is disabled."; }
    else if (test->failed) { hint = "Configuration or TX failed. Check the radio and apply again."; }
    else if (s_radio_feedback_until_ms && (int32_t)(s_radio_feedback_until_ms - s_last_tick_ms) > 0 &&
             s_radio_feedback != PX4LITE_OK) { hint = s_radio_feedback == PX4LITE_BUSY ? "Busy. Retry the command." : "Request rejected. Check the radio."; }
    else if (test->draining) { hint = "Finishing the local transmission."; }
    else if (test->running) { hint = "Stop ends this round. Normal restores regular broadcasts."; }
    else if (UiRadioCanStart()) { hint = "Ready to start. Normal restores regular broadcasts."; }
    else { hint = "Apply verifies the selected profile. Start sends only the selected round."; }
    UiText(s_row_labels[4], hint);
    for (i = 0U; i < 4U; i++) { UiText(s_row_labels[i], s_row_text[i]); }
  }
  UiText(s_page_info, s_page_info_text);
  UiRadioUpdateButtons();
}

/** @brief 本机链路、教学发送与节点配置共用既有布局池。 */
static void Display_LvglLayoutComm(void)
{
  static const char * const next_view[UI_COMM_VIEW_COUNT]={"Config >","Local >","Experiment >"};
  uint8_t closed = UiExperimentPageClosed();
  UiPanel(0U,8,62,784,272);
  if (!closed && s_comm_view == UI_COMM_EXPERIMENT && s_radio_view != UI_RADIO_CLOSED) {
    UiRadioLayout();
    App_CopyLoraLab(&s_comm_state);
    UiRadioUpdate();
    return;
  }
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
    s_row_labels[4]=UiLabel("",28,230,744,&lv_font_montserrat_16,UI_COLOR_ERROR);
    (void)UiButton("Send",26,258,224,52,UI_ACTION_LAB_COMMAND,PX4LITE_LAB_SEND,0x173749);
    (void)UiButton("Start",280,258,224,52,UI_ACTION_LAB_COMMAND,PX4LITE_LAB_START,0x214C36);
    (void)UiButton("Stop",534,258,244,52,UI_ACTION_LAB_COMMAND,PX4LITE_LAB_STOP,0x782538);
    (void)UiButton("Lab >", 534,112,244,48,UI_ACTION_RADIO_VIEW,UI_RADIO_RUN,0x173749);
    /* 在本次布局内禁用按钮，不等下一次200ms页面刷新。 */
    s_comm_tx_blocked = 0U;
    App_CopyLoraLab(&s_comm_state);
    UiLabUpdatePower();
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
/** @brief 刷新页头计数；告警列表只在自检页和告警页绘制。 */
static void Display_LvglUpdateAlarms(void)
{
  uint8_t i, rows, offset;
  if (s_alarm_available) { (void)UiFormat(s_alarm_header_text, sizeof(s_alarm_header_text), "Alarms %u", (unsigned int)s_alarm_count); }
  else { (void)UiFormat(s_alarm_header_text, sizeof(s_alarm_header_text), "Alarms N/A"); }
  UiText(s_alarm_header, s_alarm_header_text);
  if (s_current_lvgl_page == DISPLAY_HMI_PAGE_SELF_CHECK) { rows = 4U; }
  else if (s_current_lvgl_page == DISPLAY_HMI_PAGE_ALARM) { rows = 5U; }
  else { return; }
  if (s_alarm_offset >= s_alarm_count) { s_alarm_offset = 0U; }
  offset = (s_current_lvgl_page == DISPLAY_HMI_PAGE_ALARM) ? s_alarm_offset : 0U;
  for (i = 0U; i < rows; i++) {
    uint8_t index = (uint8_t)(offset + i);
    uint8_t slot = i;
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

/** @brief 自检页区分 GNSS 收数异常和断流，SD 仅挂载时可用，诊断页仍保留原始状态。 */
static const char *UiSelfCheckIndicator(Px4Lite_ModuleId_t id, Px4Lite_Result_t result,
                                        Px4Lite_State_t state, uint16_t fault, uint32_t *color)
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
  if (id == PX4LITE_MODULE_GNSS && state == PX4LITE_STATE_OFFLINE && fault == PX4LITE_FAULT_SENSOR_INVALID) {
    *color = UI_COLOR_WARN;
    return "RX ERROR";
  }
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
      result == PX4LITE_OK ? status.state : PX4LITE_STATE_UNINITIALIZED,
      result == PX4LITE_OK ? status.fault_code : PX4LITE_FAULT_NONE, &color);
  if (s_state_text[index] != state) {
    s_state_text[index] = state;
    UiText(s_state_labels[index], state);
    lv_obj_set_style_bg_color(s_dots[index], lv_color_hex(color), 0);
  }
}

/** @brief 自检页按模块编号独立轮询，两个周期同时到期时每个快照只读一次。 */
static void UiRefreshSelfCheck(uint32_t now_ms)
{
  uint8_t i;
  uint8_t gnss_due = (uint8_t)((int32_t)(now_ms - s_next_gnss_status_ms) >= 0);
  uint8_t others_due = (uint8_t)((int32_t)(now_ms - s_next_status_ms) >= 0);
  if (!gnss_due && !others_due) { return; }
  if (gnss_due) { s_next_gnss_status_ms = now_ms + UI_GNSS_STATUS_PERIOD_MS; }
  if (others_due) { s_next_status_ms = now_ms + UI_STATUS_PERIOD_MS; }
  for (i = 0U; i < UI_STATUS_COUNT; i++) {
    if (s_modules[i].id == PX4LITE_MODULE_GNSS ? gnss_due : others_due) {
      UiUpdateSelfCheckIndicator(i);
    }
  }
}

/** @brief 仅在诊断页格式化模块详细状态及资源统计。 */
static void Display_LvglUpdateModules(void)
{
  uint8_t i;
  Px4Lite_ModuleStatus_t status;
  if (s_current_lvgl_page == DISPLAY_HMI_PAGE_DIAGNOSTICS) {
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

/** @brief 模式和校准许可始终取实时状态，主屏 Freeze 只冻结读数。 */
static void UiBiasRefresh(void)
{
  App_AttitudeStatus_t st;
  uint8_t i, known = (uint8_t)(App_CopyAttitudeStatus(&st) == PX4LITE_OK);
  uint8_t blocked = (uint8_t)(!known || UiBiasBlocked(&st, 0U));
  if (!known) { (void)UiFormat(s_row_text[3], UI_ROW_TEXT_LEN, "Bias N/A"); }
  else {
    (void)UiFormat(s_row_text[3], UI_ROW_TEXT_LEN, "%s / %s%s", UiBiasName(st.bias_mode),
                   st.auto_calibrating ? "calibrating" : (st.bias_valid ? "applied" :
                   (st.bias_mode == PX4LITE_BIAS_OFF ? "raw" : "not set")), st.bias_locked ? " / locked" : "");
  }
  UiText(s_row_labels[3], s_row_text[3]);
  if (blocked == s_bias_disabled) { return; }
  for (i = UI_NAV_COUNT; i < s_button_used; ++i) {
    UiButton_t *b = &s_buttons[i];
    if (b->action != UI_ACTION_ATTITUDE || b->argument != PX4LITE_ATTITUDE_ACTION_BIAS) { continue; }
    if (blocked) { lv_obj_add_state(b->obj, LV_STATE_DISABLED); }
    else { lv_obj_clear_state(b->obj, LV_STATE_DISABLED); }
    lv_obj_set_style_bg_color(b->obj, lv_color_hex(blocked ? 0x38424BU : 0x173749U), 0);
    s_bias_disabled = blocked;
    break;
  }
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

  /* 姿态圆圈需等待文字绘制结束，保留该页扩展文字原节拍。 */
  s_next_module_page_ms = s_last_tick_ms + (module == PX4LITE_MODULE_IMU ? 200U : BUSINESS_DISPLAY_REFRESH_PERIOD_MS);
  if (result == PX4LITE_OK && status.fault_code != PX4LITE_FAULT_NONE) {
    (void)UiFormat(s_page_info_text, sizeof(s_page_info_text), "Status: %s   Fault 0x%04X", state, (unsigned int)status.fault_code);
  } else { (void)UiFormat(s_page_info_text, sizeof(s_page_info_text), "Status: %s", state); }
  UiText(s_page_info, s_page_info_text);

  if (module == PX4LITE_MODULE_GNSS) {
    if (!s_observation_frozen) { Display_LvglUpdateGnssReadings(); }
  } else if (module == PX4LITE_MODULE_IMU) {
    UiBiasRefresh();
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
#if LORA_RADIO_T12S
    (void)UiFormat(s_row_text[5], UI_ROW_TEXT_LEN, "TX power %u dBm%s", (unsigned int)config->tx_power_dbm,
                   !config->ready && !config->busy && !config->fixed_verified ? " / Use Apply CH" : "");
    (void)UiFormat(s_row_text[6], UI_ROW_TEXT_LEN, "Addr %u / %s", (unsigned int)config->radio_address,
                   config->fixed_transmission ? "Fixed" : "Transparent");
#else
    (void)UiFormat(s_row_text[5], UI_ROW_TEXT_LEN, "TX power %u dBm / Packet %u B",
                   (unsigned int)config->tx_power_dbm, (unsigned int)config->packet_bytes);
    (void)UiFormat(s_row_text[6], UI_ROW_TEXT_LEN, "Addr %u / NETID %u / %s",
                   (unsigned int)config->radio_address, (unsigned int)config->net_id,
                   config->fixed_transmission ? "Fixed" : "Transparent");
#endif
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
  static const char * const results[]={"STOPPED","RUNNING","Queued","No data","Rate limit","Unavailable","Config busy","Profile mismatch","Error","TX blocked"};
  static const char * const address[]={"Idle","Writing","Saved","Full","Motor lock","Error"};
  static const char * const radio[]={"Unknown","Busy","Ready","Profile mismatch","Timeout","I/O error","Verify failed"};
  if(s_current_lvgl_page!=DISPLAY_HMI_PAGE_HIDDEN) { return; }
  s_content_pending = 0U;
  s_next_comm_ms = s_last_tick_ms + 200U;
  App_CopyLoraLab(&s_comm_state);
  if (s_comm_view == UI_COMM_EXPERIMENT && s_radio_view != UI_RADIO_CLOSED) { UiRadioUpdate(); return; }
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
    UiLabUpdatePower();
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
    case DISPLAY_HMI_PAGE_ATTITUDE_SIM: Display_LvglLayoutAttitudeSim(); break;
    case DISPLAY_HMI_PAGE_ESC_CAL: Display_LvglLayoutEscCalibration(); break;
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

/** @brief 在显示任务内读取布局进度和LVGL未完成条带，排空后恢复空闲节拍。 */
uint8_t Display_LvglNeedsRefresh(void)
{
  lv_disp_t *disp;
  if (!s_lvgl_display_ready) { return 0U; }
  if (s_page_change_requested || s_layout_requested || s_layout_stage || s_content_pending || UiValuesPending()) { return 1U; }
  disp = lv_disp_get_default();
  return (uint8_t)(disp && disp->inv_p != 0U);
}

/** @brief 先呈现已有条带，周期读数最多多等一个常规刷新周期。 */
static uint8_t UiPeriodicReadoutDue(uint32_t now_ms, uint32_t due_ms, uint8_t flush_pending)
{
  int32_t overdue_ms = (int32_t)(now_ms - due_ms);
  return (uint8_t)(overdue_ms >= 0 &&
                   (!flush_pending || (uint32_t)overdue_ms >= BUSINESS_DISPLAY_REFRESH_PERIOD_MS));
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
  lv_disp_t *disp;
  uint8_t experiment_closed;
  uint8_t flush_pending;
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
  disp = lv_disp_get_default();
  flush_pending = (uint8_t)(disp && disp->inv_p != 0U);
  if (App_RuntimeGetUs() - started_us < budget_us) {
    if (s_layout_stage) {
      /* 各阶段只执行一次。软预算耗尽时保留阶段号，下次从该阶段继续。 */
      while (s_layout_stage && App_RuntimeGetUs() - started_us < budget_us) {
        Display_LvglLayout();
      }
    }
    else if (!experiment_closed && s_current_lvgl_page == DISPLAY_HMI_PAGE_HIDDEN &&
             (s_content_pending || UiPeriodicReadoutDue(now_ms, s_next_comm_ms, flush_pending))) {
      Display_LvglUpdateComm();
    }
    /* 圆圈在途时将右侧周期文字错峰至提交后，最多延后一个圆圈周期。
       触摸、换页、告警和冻结切换仍走原路径，长帧不会饿死文字刷新。 */
    else if (!experiment_closed && UiHasExperimentReadings() &&
             UiPeriodicReadoutDue(now_ms, s_next_module_page_ms,
               (uint8_t)(s_current_lvgl_page != DISPLAY_HMI_PAGE_AIRCRAFT && flush_pending)) &&
             (s_current_lvgl_page != DISPLAY_HMI_PAGE_AIRCRAFT || !Display_HudPresent_IsBuilding() ||
              (uint32_t)(now_ms - s_next_module_page_ms) >= DISPLAY_LVGL_HUD_PERIOD_MS)) {
      Display_LvglUpdateExperimentModule(UiExperimentPageModule());
    }
#if BUSINESS_ENABLE_LOCAL_OBSERVATION
    else if (s_current_lvgl_page == DISPLAY_HMI_PAGE_OBSERVE &&
             (s_content_pending || UiPeriodicReadoutDue(now_ms, s_observe_due_ms, flush_pending))) {
      Display_LvglUpdateObservation();
      s_observe_due_ms = now_ms + 200U;
    }
#endif
    else if (s_current_lvgl_page == DISPLAY_HMI_PAGE_RECORD &&
             (s_content_pending || UiPeriodicReadoutDue(now_ms, s_secondary_due_ms, flush_pending))) {
      Display_LvglUpdateRecording();
      s_secondary_due_ms = now_ms + 200U;
    }
    else if (s_current_lvgl_page == DISPLAY_HMI_PAGE_SERIAL &&
             (s_content_pending || UiPeriodicReadoutDue(now_ms, s_secondary_due_ms, flush_pending))) {
      Display_LvglUpdateSerial();
      s_secondary_due_ms = now_ms + 200U;
    }
    else if (s_current_lvgl_page == DISPLAY_HMI_PAGE_ESC_CAL &&
             (s_content_pending || (int32_t)(now_ms-s_secondary_due_ms)>=0)) { Display_LvglUpdateEscCalibration(); }
    else if (s_current_lvgl_page == DISPLAY_HMI_PAGE_ESC_CAL) { UiEscCalPreview(now_ms); }
    else if (s_current_lvgl_page == DISPLAY_HMI_PAGE_ATTITUDE_SIM && (s_content_pending ||
             s_sim_rendered_status != App_AttitudeSimResult()->status ||
             (s_sim_rendered_status == APP_SIM_RUNNING && (int32_t)(now_ms-s_secondary_due_ms)>=0))) {
      Display_LvglUpdateAttitudeSim();
    }
    else if (!experiment_closed && s_current_lvgl_page == DISPLAY_HMI_PAGE_DETAILS &&
             (s_content_pending || UiPeriodicReadoutDue(now_ms, s_details_due_ms, flush_pending))) {
      if (s_imu_view != UI_IMU_CLOSED) { UiImuRefresh(); s_details_due_ms = now_ms + 200U; }
      else { Display_LvglUpdateDetails(); s_details_due_ms = now_ms + BUSINESS_DISPLAY_REFRESH_PERIOD_MS; }
    }
#if PX4LITE_ENABLE_LOCAL_CAPTURE
    else if (!experiment_closed && (s_current_lvgl_page == DISPLAY_HMI_PAGE_INSPECTOR ||
             s_current_lvgl_page == DISPLAY_HMI_PAGE_NMEA) &&
             (s_content_pending || UiPeriodicReadoutDue(now_ms, s_secondary_due_ms, flush_pending))) {
      Display_LvglUpdateInspector();
      s_secondary_due_ms = now_ms + (s_inspector_mode ? 200U : 1000U);
    }
#endif
    else if (s_current_lvgl_page == DISPLAY_HMI_PAGE_SELF_CHECK) { UiRefreshSelfCheck(now_ms); }
    else if (s_current_lvgl_page == DISPLAY_HMI_PAGE_DIAGNOSTICS && (int32_t)(now_ms - s_next_status_ms) >= 0) { Display_LvglUpdateModules(); s_next_status_ms = now_ms + UI_DIAGNOSTICS_PERIOD_MS; }
  }
  if (UiMotorInputPage()) {
    if (App_IsMotorPowerInhibited() != s_motor_power_inhibited) { UiMotorLockControls(); }
    UiText(s_freeze_label, s_motor_power_inhibited ? "Power inhibited" : s_control_feedback);
  } else if (s_current_lvgl_page == DISPLAY_HMI_PAGE_DETAILS) { UiText(s_freeze_label, s_control_feedback); }
  if (!s_layout_stage) {
    UiApplyPendingValues(started_us, budget_us);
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
    /* 圆圈由独立快照驱动，常规数字不能把绘制中帧退回旧角度或重新失效尾带。 */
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
  if (page != s_current_lvgl_page && s_current_lvgl_page == DISPLAY_HMI_PAGE_ESC_CAL) {
    if (App_RequestEscCalibration(PX4LITE_ESC_CANCEL) != PX4LITE_OK) {
      s_content_pending = 1U;
      return DISPLAY_ERROR;
    }
  }
  if (page <= DISPLAY_HMI_PAGE_ALARM) { s_primary_page = page; }
  if (page != s_current_lvgl_page) { s_motor_held = 0U; }
  if (page == DISPLAY_HMI_PAGE_ESC_CAL && page != s_current_lvgl_page) {
    s_esc_cal_percent = 0U;
    s_esc_cal_touched = 0U;
    s_esc_cal_request = PX4LITE_OK;
  }
  s_imu_view = UI_IMU_CLOSED;
  if (page == DISPLAY_HMI_PAGE_DETAILS) {
    s_details_kind = s_primary_page == DISPLAY_HMI_PAGE_FLIGHT ? UI_DETAILS_POWER :
      (s_primary_page == DISPLAY_HMI_PAGE_DATA ? UI_DETAILS_GNSS :
       (s_primary_page == DISPLAY_HMI_PAGE_MOTOR ? UI_DETAILS_MOTOR : UI_DETAILS_IMU));
  }
  if (page != DISPLAY_HMI_PAGE_HIDDEN) { s_radio_view = UI_RADIO_CLOSED; }
  s_current_lvgl_page = page;
  s_motor_lock_touch_target = UI_MOTOR_LOCK_TOUCH_NONE;
  LvPortDisp_AbortHudFrame();
  s_hud.ready=0U;s_hud_polled=0U;
  s_layout_requested = 1U;
  return DISPLAY_OK;
}

/** @brief 缓存所有告警；普通页只因告警数量或有效性变化重绘页头。 */
void Display_LvglSetAlarmSnapshot(const App_AlarmSnapshot_t *alarm, const uint32_t *packed, uint16_t count)
{
  uint16_t i;
  uint8_t changed;
  uint8_t available = (alarm != 0) ? 1U : 0U;
  uint8_t list_page = (uint8_t)(s_current_lvgl_page == DISPLAY_HMI_PAGE_SELF_CHECK ||
                                s_current_lvgl_page == DISPLAY_HMI_PAGE_ALARM);
  if (count > UI_ALARM_CAP) { count = UI_ALARM_CAP; }
  if (!packed || !available) { count = 0U; }
  changed = (uint8_t)((s_alarm_count != count) || (s_alarm_available != available));
  if (available) {
    for (i = 0U; list_page && i < PX4LITE_MODULE_COUNT; ++i) {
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
    if (list_page && s_alarm_packed[i] != value) { changed = 1U; }
    s_alarm_packed[i] = value;
  }
  s_alarm_count = count;
  s_alarm_available = available;
  if (changed && s_workspace_ready && !s_layout_requested && !s_layout_stage &&
      !s_page_change_requested) { Display_LvglUpdateAlarms(); }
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
