/**
 * @file test_display_module_pages.c
 * @brief 树莓派控制页的切换、关闭和可读统计回归。
 * @details 使用真实 App 和 LVGL 页面逻辑，控件由固定主机替身提供。
 */
#include <assert.h>
#include <stdio.h>

typedef int BaseType_t;
typedef void *TaskHandle_t;
#include "../../Business/Src/app_data_api.c"
#include "../../Display/Src/display_lvgl.c"
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wmissing-field-initializers"
#include "../../Display/Src/display_lvgl_font_zh.c"
#pragma GCC diagnostic pop

#define TEST_OBJECTS (UI_LABEL_COUNT + UI_BUTTON_COUNT * 2U + UI_STATUS_COUNT + 9U)
static lv_obj_t s_objects[TEST_OBJECTS];
static const char *s_text[TEST_OBJECTS];
static Px4Lite_ModuleExperimentDisplay_t s_framework_display;
static Px4Lite_RemoteNodeStatus_t s_framework_peer;
static Px4Lite_ModuleStatus_t s_framework_status;
static Px4Lite_SensorGnss_t s_framework_gnss;
static Px4Lite_SensorImu_t s_framework_imu;
static Px4Lite_MotorOutputs_t s_framework_motor;
static Px4Lite_EscCalStatus_t s_esc_mock;
static unsigned s_esc_calls;
static lv_area_t s_esc_dirty[24];
static unsigned s_esc_dirty_count;
static uint16_t s_esc_redraw_height;
static uint8_t s_esc_frame_pending;

/** @brief UI 专项模拟 Control 已确认的校准阶段与脉宽。 */
Px4Lite_Result_t Px4Lite_ControlEscCalibrate(Px4Lite_EscCalAction_t action)
{
  s_esc_calls++;
  if (action == PX4LITE_ESC_HIGH) { s_esc_mock.phase = PX4LITE_ESC_CAL_CHECK_OFF; }
  else if (action == PX4LITE_ESC_LOW) {
    s_esc_mock.phase = PX4LITE_ESC_CAL_LOW;
    s_esc_mock.output_us = 1000U;
  } else if (action == PX4LITE_ESC_CANCEL) { s_esc_mock.phase = PX4LITE_ESC_CAL_ABORTED; }
  return PX4LITE_OK;
}

Px4Lite_Result_t Px4Lite_ControlCopyEscCalibration(Px4Lite_EscCalStatus_t *out)
{ *out = s_esc_mock; return PX4LITE_OK; }
static Px4Lite_AttitudeStatus_t s_bias_status;
static unsigned s_bias_calls;
static Px4Lite_AttitudeAction_t s_last_bias_action;
static Px4Lite_ImuLabView_t s_framework_imu_lab;
static Px4Lite_ImuLabRequest_t s_imu_request;
static uint8_t s_imu_read_group;
static unsigned s_imu_requests;
static unsigned s_imu_record_reads;
static int s_imu_bad_record = -1;
static Px4Lite_LabSnapshot_t s_framework_lab;
static unsigned s_lab_requests;
static Px4Lite_LabOperation_t s_last_operation;
static Px4Lite_LabRequest_t s_last_lab_request;
static Px4Lite_Result_t s_lab_rc = PX4LITE_OK;
static unsigned s_page_requests;

const lv_font_t display_lvgl_numeric_16 = {0};
const lv_font_t lv_font_montserrat_14 = {0};
const lv_font_t lv_font_montserrat_12 = {0};
const lv_font_t lv_font_montserrat_16 = {0};
const lv_font_t lv_font_montserrat_24 = {0};

/** @brief 提供最后受理的实际 Framework 快照类型，页面逻辑由生产代码执行。 */
void Px4Lite_ModuleExperimentCopyDisplay(Px4Lite_ModuleExperimentDisplay_t *out) { *out = s_framework_display; }
Px4Lite_Result_t Px4Lite_GetModuleStatus(Px4Lite_ModuleId_t id, Px4Lite_ModuleStatus_t *out)
{ *out = s_framework_status; out->module_id = id; out->state = PX4LITE_STATE_ONLINE; return PX4LITE_OK; }
uint32_t Px4Lite_PlatformGetMs(void) { return s_last_tick_ms; }
Px4Lite_Result_t Px4Lite_CopyGnss(Px4Lite_SensorGnss_t *out)
{ *out = s_framework_gnss; return PX4LITE_OK; }
Px4Lite_Result_t Px4Lite_CopyImuLatest(Px4Lite_SensorImu_t *out)
{ *out = s_framework_imu; return PX4LITE_OK; }
/** @brief 提供教学组快照并验证最后一列积分视图未越界复制。 */
Px4Lite_Result_t Px4Lite_CopyImuLab(uint8_t group, Px4Lite_ImuLabView_t *out, uint32_t now_ms)
{
  assert(group < IMULAB_GROUPS && now_ms == s_last_tick_ms);
  s_imu_read_group = group;
  *out = s_framework_imu_lab;
  return PX4LITE_OK;
}
/** @brief 仅记录请求，不在主机显示替身中模拟估计器运算。 */
Px4Lite_Result_t Px4Lite_RequestImuLab(const Px4Lite_ImuLabRequest_t *request)
{
  s_imu_request = *request;
  s_imu_requests++;
  return PX4LITE_OK;
}
/** @brief 按索引合成历史帧，校验 UI 一次最多复制当前页五条，不用实时帧替换历史。 */
Px4Lite_Result_t Px4Lite_CopyImuRecord(uint8_t index, Px4Lite_ImuLabFrame_t *out)
{
  assert(index < s_framework_imu_lab.record_count && index < IMULAB_RECORD_CAPACITY);
  ++s_imu_record_reads;
  if (index == s_imu_bad_record) { return PX4LITE_NOT_READY; }
  memset(out, 0, sizeof(*out));
  out->valid = 1U;
  out->sequence = 1000U + index;
  out->sample_ms = 1234567000U + index;
  out->temp_cdeg = 2350;
  out->bias_mode = PX4LITE_BIAS_MANUAL;
  out->bias_valid = 1U;
  out->accel[0] = (float)index + 12.0f;
  out->gyro[0] = (float)index + 0.125f;
  out->fusion[1] = (float)index + 10.5f;
  return PX4LITE_OK;
}
Px4Lite_Result_t Px4Lite_CopyMotor(Px4Lite_MotorOutputs_t *out)
{ *out = s_framework_motor; return out->header.valid ? PX4LITE_OK : PX4LITE_NOT_READY; }
Px4Lite_Result_t Px4Lite_CopyAttitudeStatus(Px4Lite_AttitudeStatus_t *out)
{ *out = s_bias_status; return PX4LITE_OK; }
/** @brief 只记录由显示层准入的动作，不替估计器提交操作或提前切换模式。 */
Display_Result_t Display_RequestAttitudeAction(Px4Lite_AttitudeAction_t action)
{ ++s_bias_calls; s_last_bias_action = action; return DISPLAY_OK; }
Px4Lite_Result_t Px4Lite_CopyBaro(Px4Lite_SensorBaro_t *out)
{ memset(out, 0, sizeof(*out)); return PX4LITE_NOT_READY; }
Px4Lite_Result_t Px4Lite_CopyBattery2(Px4Lite_BatteryStatus_t *out)
{ memset(out, 0, sizeof(*out)); return PX4LITE_NOT_READY; }
Px4Lite_Result_t Px4Lite_CopySerialMonitor(Px4Lite_SerialMonitor_t *out)
{ memset(out, 0, sizeof(*out)); return PX4LITE_NOT_READY; }
Px4Lite_Result_t Px4Lite_CopyRecording(Px4Lite_RecordingStatus_t *out)
{ memset(out, 0, sizeof(*out)); return PX4LITE_NOT_READY; }
uint8_t Px4Lite_ControlIsPowerInhibited(void) { return 1U; }
Px4Lite_Result_t Px4Lite_CaptureCopyStatus(Px4Lite_CaptureStatus_t *out)
{ memset(out, 0, sizeof(*out)); return PX4LITE_NOT_READY; }
Px4Lite_Result_t Px4Lite_CopySelectedRemoteStatus(Px4Lite_RemoteNodeStatus_t *out, uint32_t now_ms)
{ (void)now_ms; *out = s_framework_peer; return out->node_id ? PX4LITE_OK : PX4LITE_NOT_READY; }
void Px4Lite_LoraLabCopy(Px4Lite_LabSnapshot_t *out) { *out = s_framework_lab; }
/** @brief 仅记录真正通过显示层发送条件的请求。 */
Px4Lite_Result_t Px4Lite_LoraLabRequest(const Px4Lite_LabRequest_t *request)
{ s_lab_requests++; s_last_operation = request->operation; s_last_lab_request = *request; return s_lab_rc; }
uint8_t Px4Lite_IdentityGetNodeId(void) { return 1U; }
void Px4Lite_IdentityFormatVendorProductId(char *out, uint8_t capacity)
{ (void)snprintf(out, capacity, "DCDW-001"); }
void LvPortDisp_AbortHudFrame(void) {}
void LvPortDisp_SetEscTrackArea(uint16_t x, uint16_t y, uint16_t width, uint16_t height)
{
  (void)x; (void)y; (void)width;
  s_esc_redraw_height = height;
}
uint8_t LvPortDisp_EscTrackPending(void) { return s_esc_frame_pending; }
uint8_t LvPortIndev_IsRegistered(void) { return 0U; }
void Display_Gt911_GetStatus(Display_Gt911Status_t *out) { memset(out, 0, sizeof(*out)); }
Display_Result_t Display_SetHmiPage(Display_HmiPage_t page)
{ s_page_requests++; return Display_LvglSetPage(page); }
const lv_font_t *Display_LvglNumericFont(const lv_font_t *font) { return font; }
void lv_label_set_text_static(lv_obj_t *obj, const char *text) { s_text[obj - s_objects] = text; }
char *lv_label_get_text(const lv_obj_t *obj)
{ const char *text = s_text[obj - s_objects]; return (char *)(text ? text : ""); }
void lv_obj_set_pos(lv_obj_t *obj, lv_coord_t x, lv_coord_t y) { obj->coords.x1=x; obj->coords.y1=y; }
void lv_obj_set_size(lv_obj_t *obj, lv_coord_t w, lv_coord_t h)
{ obj->coords.x2=obj->coords.x1+w-1; obj->coords.y2=obj->coords.y1+h-1; }
void lv_obj_get_coords(const lv_obj_t *obj, lv_area_t *coords) { *coords = obj->coords; }
void lv_obj_invalidate_area(const lv_obj_t *obj, const lv_area_t *area)
{
  assert(obj == s_esc_cal_track);
  assert(area->x1 >= obj->coords.x1 && area->x2 <= obj->coords.x2);
  assert(area->y1 >= obj->coords.y1 && area->y2 <= obj->coords.y2);
  assert(s_esc_dirty_count < sizeof(s_esc_dirty)/sizeof(s_esc_dirty[0]));
  s_esc_dirty[s_esc_dirty_count++] = *area;
}
void lv_obj_set_height(lv_obj_t *obj, lv_coord_t h) { (void)obj; (void)h; }
void lv_label_set_long_mode(lv_obj_t *obj, lv_label_long_mode_t mode) { (void)obj; (void)mode; }
lv_label_long_mode_t lv_label_get_long_mode(const lv_obj_t *obj) { (void)obj; return LV_LABEL_LONG_CLIP; }
void lv_obj_set_style_text_font(lv_obj_t *obj, const lv_font_t *font, lv_style_selector_t selector)
{ (void)obj; (void)font; (void)selector; }
void lv_obj_set_style_text_color(lv_obj_t *obj, lv_color_t color, lv_style_selector_t selector)
{ (void)obj; (void)color; (void)selector; }
void lv_obj_set_style_bg_color(lv_obj_t *obj, lv_color_t color, lv_style_selector_t selector)
{ (void)obj; (void)color; (void)selector; }
void lv_obj_add_flag(lv_obj_t *obj, lv_obj_flag_t flag) { obj->flags |= flag; }
void lv_obj_clear_flag(lv_obj_t *obj, lv_obj_flag_t flag) { obj->flags &= ~flag; }
void lv_obj_add_state(lv_obj_t *obj, lv_state_t state) { obj->state |= state; }
void lv_obj_clear_state(lv_obj_t *obj, lv_state_t state) { obj->state &= ~state; }
lv_indev_t *lv_indev_get_next(lv_indev_t *indev) { (void)indev; return NULL; }
void lv_indev_reset(lv_indev_t *indev, lv_obj_t *obj) { (void)indev; (void)obj; }
void lv_indev_wait_release(lv_indev_t *indev) { (void)indev; }
lv_res_t lv_event_send(lv_obj_t *obj, lv_event_code_t code, void *param)
{ (void)obj; (void)code; (void)param; return LV_RES_OK; }
bool lv_slider_is_dragged(const lv_obj_t *obj) { (void)obj; return false; }
void lv_bar_set_range(lv_obj_t *obj, int32_t min, int32_t max)
{ (void)obj; (void)min; (void)max; }
void lv_bar_set_value(lv_obj_t *obj, int32_t value, lv_anim_enable_t anim)
{ (void)obj; (void)value; (void)anim; }
lv_style_value_t lv_obj_get_style_prop(const lv_obj_t *obj, lv_part_t part, lv_style_prop_t property)
{ lv_style_value_t value; (void)obj; (void)part; (void)property; value.ptr = &display_lvgl_font_zh_16; return value; }

/** @brief 绑定主机侧固定池，绘制调用不能分配对象。 */
static void BindPool(void)
{
  unsigned i;
  memset(s_objects, 0, sizeof(s_objects));
  memset(s_text, 0, sizeof(s_text));
  memset(s_row_labels, 0, sizeof(s_row_labels));
  memset(s_value_slots, 0, sizeof(s_value_slots));
  memset(s_value_valid, 0, sizeof(s_value_valid));
  s_label_used = s_button_used = 0U;
  for (i = 0U; i < UI_LABEL_COUNT; i++) { s_labels[i] = &s_objects[i]; }
  for (i = 0U; i < UI_BUTTON_COUNT; i++) {
    s_buttons[i].obj = &s_objects[UI_LABEL_COUNT + i * 2U];
    s_buttons[i].label = &s_objects[UI_LABEL_COUNT + i * 2U + 1U];
  }
  for (i = 0U; i < UI_STATUS_COUNT; i++) { s_dots[i] = &s_objects[UI_LABEL_COUNT + UI_BUTTON_COUNT * 2U + i]; }
  for (i = 0U; i < sizeof(s_panels) / sizeof(s_panels[0]); i++) { s_panels[i] = &s_objects[TEST_OBJECTS - 8U + i]; }
  for (i = 0U; i < 4U; i++) { s_motor_pwm_bars[i] = &s_objects[TEST_OBJECTS - 5U + i]; }
  s_attitude_obj = &s_objects[TEST_OBJECTS - 1U];
  s_esc_cal_track = &s_objects[TEST_OBJECTS - 9U];
}

/** @brief 共享状态快照经真实 App 入口进入显示所有者。 */
static void ApplyDisplay(void)
{
  App_ModuleExperimentDisplay_t snapshot;
  App_CopyModuleExperimentDisplay(&snapshot);
  UiApplyExperimentDisplay(&snapshot);
}

/** @brief 只对已挂载的生产标签检查文本，避免缺少布局时解引用空指针。 */
static void AssertLabelContains(lv_obj_t *label, const char *expected)
{
  assert(label != NULL);
  assert(strstr(lv_label_get_text(label), expected) != NULL);
}

/** @brief 按实际刷新过程完成页面各个布局阶段。 */
static void CompleteLayout(void)
{
  assert(s_layout_requested);
  s_layout_requested = 0U;
  s_layout_stage = 1U;
  do { Display_LvglLayout(); } while (s_layout_stage != 0U);
}

/** @brief 通过可见标签验证字段标题和测量值，不依赖标签分配顺序。 */
static int HasVisibleLabel(const char *text)
{
  unsigned i;
  for (i = 0U; i < s_label_used; i++) {
    if (!(s_labels[i]->flags & LV_OBJ_FLAG_HIDDEN) && strcmp(lv_label_get_text(s_labels[i]), text) == 0) {
      return 1;
    }
  }
  return 0;
}

/** @brief 顺序轮询展示五个入口，关闭只影响所属页，重复开启回到通信本机页。 */
static void TestRoutes(void)
{
  static const Px4Lite_ModuleId_t modules[] = {PX4LITE_MODULE_GNSS, PX4LITE_MODULE_IMU,
    PX4LITE_MODULE_BARO, PX4LITE_MODULE_LORA, PX4LITE_MODULE_REMOTE_ID};
  static const Display_HmiPage_t pages[] = {DISPLAY_HMI_PAGE_DATA, DISPLAY_HMI_PAGE_AIRCRAFT,
    DISPLAY_HMI_PAGE_BARO, DISPLAY_HMI_PAGE_HIDDEN, DISPLAY_HMI_PAGE_REMOTE_ID};
  lv_font_glyph_dsc_t glyph;
  unsigned i;
  s_lvgl_display_ready = 1U;
  ApplyDisplay();
  assert(s_page_requests == 0U && s_current_lvgl_page == DISPLAY_HMI_PAGE_SELF_CHECK);

  for (i = 0U; i < sizeof(modules) / sizeof(modules[0]); i++) {
    s_framework_display.page_sequence++;
    s_framework_display.page_module = modules[i];
    s_observation_frozen = 1U;
    ApplyDisplay();
    assert(s_current_lvgl_page == pages[i] && !s_observation_frozen && !UiExperimentPageClosed());
  }

  (void)Display_LvglSetValue(DISPLAY_HMI_VAR_GNSS_SAT_COUNT, 12U);
  s_framework_display.disabled_mask = 1UL << PX4LITE_MODULE_GNSS;
  s_layout_requested = 0U;
  ApplyDisplay();
  assert(s_current_lvgl_page == DISPLAY_HMI_PAGE_REMOTE_ID && !UiExperimentPageClosed() && !s_layout_requested);
  assert(s_value_valid[DISPLAY_HMI_VAR_GNSS_SAT_COUNT] == 0U);
  s_framework_display.disabled_mask |= 1UL << PX4LITE_MODULE_REMOTE_ID;
  ApplyDisplay();
  assert(s_page_requests == 5U && s_current_lvgl_page == DISPLAY_HMI_PAGE_REMOTE_ID);
  assert(s_layout_requested && UiExperimentPageClosed());
  assert(display_lvgl_font_zh_16.get_glyph_dsc(&display_lvgl_font_zh_16, &glyph, 0x5DF2U, 0x5173U));
  assert(display_lvgl_font_zh_16.get_glyph_dsc(&display_lvgl_font_zh_16, &glyph, 0x5173U, 0x95EDU));
  assert(display_lvgl_font_zh_16.get_glyph_dsc(&display_lvgl_font_zh_16, &glyph, 0x95EDU, 0U));
  assert(display_lvgl_font_zh_16.get_glyph_dsc(&display_lvgl_font_zh_16, &glyph, 0x6253U, 0x5F00U));
  assert(display_lvgl_font_zh_16.get_glyph_dsc(&display_lvgl_font_zh_16, &glyph, 0x5F00U, 0U));

  assert(Display_SetHmiPage(DISPLAY_HMI_PAGE_AIRCRAFT) == DISPLAY_OK);
  assert(Display_SetHmiPage(DISPLAY_HMI_PAGE_DETAILS) == DISPLAY_OK && s_details_kind == UI_DETAILS_IMU);
  s_framework_display.disabled_mask |= 1UL << PX4LITE_MODULE_IMU;
  ApplyDisplay();
  assert(s_current_lvgl_page == DISPLAY_HMI_PAGE_DETAILS && UiExperimentPageClosed());

  s_comm_view = UI_COMM_CONFIG;
  s_framework_display.page_sequence++;
  s_framework_display.page_module = PX4LITE_MODULE_LORA;
  ApplyDisplay();
  assert(s_current_lvgl_page == DISPLAY_HMI_PAGE_HIDDEN && s_comm_view == UI_COMM_LOCAL);
  BindPool();
  (void)Display_LvglSetValue(DISPLAY_HMI_VAR_LORA_TX_COUNT, 12U);
  (void)Display_LvglSetValue(DISPLAY_HMI_VAR_LORA_RX_COUNT, 17U);
  Display_LvglLayoutComm();
  assert(strcmp(lv_label_get_text(s_value_slots[DISPLAY_HMI_VAR_LORA_TX_COUNT].label), "12") == 0);
  assert(strcmp(lv_label_get_text(s_value_slots[DISPLAY_HMI_VAR_LORA_RX_COUNT].label), "17") == 0);
}

/** @brief 每个远端主入口关闭时保留框架、读数标为不可用，开启后恢复实时内容。 */
static void TestClosedPrimaryPages(void)
{
  static const struct {
    Px4Lite_ModuleId_t module;
    Display_HmiPage_t page;
    const char *field;
    Display_HmiVariableId_t value_id;
    uint32_t value;
  } pages[] = {
    {PX4LITE_MODULE_GNSS, DISPLAY_HMI_PAGE_DATA, "Sats used", DISPLAY_HMI_VAR_GNSS_SAT_COUNT, 13U},
    {PX4LITE_MODULE_IMU, DISPLAY_HMI_PAGE_AIRCRAFT, "Roll", DISPLAY_HMI_VAR_ROLL, 123U},
    {PX4LITE_MODULE_BARO, DISPLAY_HMI_PAGE_BARO, "Pressure", DISPLAY_HMI_VAR_PRESSURE, 101325U},
    {PX4LITE_MODULE_LORA, DISPLAY_HMI_PAGE_HIDDEN, "RX frames", DISPLAY_HMI_VAR_LORA_RX_COUNT, 356U},
    {PX4LITE_MODULE_REMOTE_ID, DISPLAY_HMI_PAGE_REMOTE_ID, "UART4 submitted frames",
     DISPLAY_HMI_VAR_COUNT, 789U}
  };
  unsigned i;

  BindPool();
  s_workspace_ready = 1U;
  s_framework_display.disabled_mask = 0U;
  ApplyDisplay();
  for (i = 0U; i < sizeof(pages) / sizeof(pages[0]); i++) {
    Px4Lite_ModuleId_t module = pages[i].module;
    Display_HmiVariableId_t value_id = pages[i].value_id;
    lv_obj_t *live_label;
    const char *live_value;
    char previous[DISPLAY_LVGL_VALUE_TEXT_LEN];
    unsigned button;
    unsigned open = 0U;

    s_framework_display.page_sequence++;
    s_framework_display.page_module = module;
    s_framework_display.remote_id_submitted_count = pages[i].value;
    ApplyDisplay();
    if (value_id < DISPLAY_HMI_VAR_COUNT) {
      assert(Display_LvglSetValue(value_id, pages[i].value) == DISPLAY_OK);
    }
    CompleteLayout();
    assert(s_current_lvgl_page == pages[i].page && HasVisibleLabel(pages[i].field));
    live_label = value_id < DISPLAY_HMI_VAR_COUNT ? s_value_slots[value_id].label : s_row_labels[0];
    assert(live_label != NULL);
    live_value = lv_label_get_text(live_label);
    assert(*live_value != '\0' && strcmp(live_value, "N/A") != 0);
    (void)snprintf(previous, sizeof(previous), "%s", live_value);
    if (module == PX4LITE_MODULE_IMU) {
      s_hud.ready = s_hud.valid = s_observation_frozen = 1U;
    } else if (module == PX4LITE_MODULE_LORA) {
      s_comm_view = UI_COMM_CONFIG;
    }

    s_framework_display.disabled_mask = 1UL << module;
    ApplyDisplay();
    CompleteLayout();
    assert(s_current_lvgl_page == pages[i].page && UiExperimentPageClosed());
    assert(HasVisibleLabel(pages[i].field));
    assert(!(live_label->flags & LV_OBJ_FLAG_HIDDEN));
    assert(strcmp(lv_label_get_text(live_label), "N/A") == 0);
    assert(!HasVisibleLabel(previous));
    assert(!(s_panels[0]->flags & LV_OBJ_FLAG_HIDDEN));
    assert(!HasVisibleLabel("Active Alarms") && s_alarm_header != NULL);
    assert(s_value_slots[DISPLAY_HMI_VAR_VIEW_NODE_ID].label != NULL);
    assert(s_value_slots[DISPLAY_HMI_VAR_FLIGHT_TIME_S].label != NULL);
    AssertLabelContains(s_page_info, "\xE5\xB7\xB2\xE5\x85\xB3\xE9\x97\xAD");
    for (button = UI_NAV_COUNT; button < s_button_used; button++) {
      UiButton_t *control = &s_buttons[button];
      if (control->action == UI_ACTION_MODULE_OPEN) {
        assert(control->argument == module);
        AssertLabelContains(control->label, "\xE6\x89\x93\xE5\xBC\x80");
        open++;
      } else {
        assert(control->action == UI_ACTION_PAGE || control->action == UI_ACTION_BACK);
        assert(control->argument != DISPLAY_HMI_PAGE_DETAILS);
      }
    }
    assert(open == 1U);
    switch (module) {
      case PX4LITE_MODULE_GNSS:
        AssertLabelContains(s_row_labels[0], "Position age N/A");
        AssertLabelContains(s_row_labels[1], "Course N/A");
        break;
      case PX4LITE_MODULE_IMU:
        assert(!(s_attitude_obj->flags & LV_OBJ_FLAG_HIDDEN));
        assert(!Display_LvglAttitudeValid() && !s_observation_frozen);
        AssertLabelContains(s_row_labels[0], "Accel mg");
        AssertLabelContains(s_row_labels[1], "Gyro mdps");
        for (unsigned row = 0U; row < 2U; row++) {
          AssertLabelContains(s_row_labels[row], "X N/A");
          AssertLabelContains(s_row_labels[row], "Y N/A");
          AssertLabelContains(s_row_labels[row], "Z N/A");
        }
        AssertLabelContains(s_row_labels[2], "Sample age N/A");
        AssertLabelContains(s_row_labels[2], "Interval N/A");
        assert(HasVisibleLabel("Calibration N/A"));
        break;
      case PX4LITE_MODULE_BARO:
        AssertLabelContains(s_row_labels[0], "Sample age N/A");
        AssertLabelContains(s_row_labels[1], "Read errors N/A");
        AssertLabelContains(s_row_labels[1], "Recoveries N/A");
        break;
      case PX4LITE_MODULE_LORA:
        AssertLabelContains(s_page_info, "Actual CH N/A");
        AssertLabelContains(s_row_labels[0], "RX node N/A");
        AssertLabelContains(s_row_labels[0], "Frames N/A");
        AssertLabelContains(s_row_labels[1], "Peer heartbeat N/A");
        AssertLabelContains(s_row_labels[1], "Peer loss est. N/A");
        AssertLabelContains(s_row_labels[2], "Lab TX N/A");
        AssertLabelContains(s_row_labels[2], "RX CRC errors N/A");
        AssertLabelContains(s_row_labels[2], "RX drops N/A");
        break;
      case PX4LITE_MODULE_REMOTE_ID:
        AssertLabelContains(s_row_labels[1], "TX errors: N/A");
        AssertLabelContains(s_row_labels[1], "DMA busy: N/A");
        AssertLabelContains(s_row_labels[2], "Last submit N/A");
        AssertLabelContains(s_row_labels[3], "N/A");
        assert(!HasVisibleLabel("DCDW-001"));
        break;
      default:
        assert(0);
    }
    if (value_id < DISPLAY_HMI_VAR_COUNT) {
      assert(s_value_slots[value_id].label == NULL);
      assert(Display_LvglSetValue(value_id, pages[i].value) == DISPLAY_OK);
      Display_LvglApplyValue(value_id);
      assert(strcmp(lv_label_get_text(live_label), "N/A") == 0);
      assert(!HasVisibleLabel(previous));
    }

    s_framework_display.disabled_mask = 0U;
    s_framework_display.page_sequence++;
    ApplyDisplay();
    CompleteLayout();
    assert(s_current_lvgl_page == pages[i].page && !UiExperimentPageClosed());
    if (value_id < DISPLAY_HMI_VAR_COUNT) {
      assert(s_value_slots[value_id].label != NULL);
      if (module != PX4LITE_MODULE_LORA) { assert(!HasVisibleLabel(previous)); }
      assert(Display_LvglSetValue(value_id, pages[i].value) == DISPLAY_OK);
      Display_LvglApplyValue(value_id);
    }
    assert(HasVisibleLabel(previous));
    for (button = UI_NAV_COUNT; button < s_button_used; button++) {
      assert(s_buttons[button].action != UI_ACTION_MODULE_OPEN);
    }
  }
}

/** @brief 独立模块页不占用底栏入口，仍能返回切屏前的主页面。 */
static void TestModuleNavigationHighlight(void)
{
  static const Px4Lite_ModuleId_t modules[] = {
    PX4LITE_MODULE_BARO, PX4LITE_MODULE_LORA, PX4LITE_MODULE_REMOTE_ID
  };
  unsigned i;

  BindPool();
  for (i = 0U; i < sizeof(modules) / sizeof(modules[0]); i++) {
    s_framework_display.page_module = PX4LITE_MODULE_IMU;
    s_framework_display.page_sequence++;
    ApplyDisplay();
    CompleteLayout();
    assert(s_nav_highlight == DISPLAY_HMI_PAGE_AIRCRAFT);

    s_framework_display.page_module = modules[i];
    s_framework_display.page_sequence++;
    ApplyDisplay();
    CompleteLayout();
    assert(UiExperimentPageModule() == modules[i] && !UiExperimentPageClosed());
    assert(s_nav_highlight == DISPLAY_HMI_PAGE_LOGO && s_primary_page == DISPLAY_HMI_PAGE_AIRCRAFT);

    s_framework_display.disabled_mask = 1UL << modules[i];
    ApplyDisplay();
    CompleteLayout();
    assert(UiExperimentPageClosed());
    assert(s_nav_highlight == DISPLAY_HMI_PAGE_LOGO && s_primary_page == DISPLAY_HMI_PAGE_AIRCRAFT);

    s_framework_display.disabled_mask = 0U;
    ApplyDisplay();
    CompleteLayout();
    assert(Display_LvglSetPage(s_primary_page) == DISPLAY_OK);
    CompleteLayout();
    assert(s_current_lvgl_page == DISPLAY_HMI_PAGE_AIRCRAFT && s_nav_highlight == DISPLAY_HMI_PAGE_AIRCRAFT);
  }
}

/** @brief 收包摘要显示真实 App 转换后的单个对端状态，区分数据有效与节点冲突。 */
static void TestSelectedLoraPeer(void)
{
  assert(Display_LvglSetPage(DISPLAY_HMI_PAGE_HIDDEN) == DISPLAY_OK);
  s_comm_view = UI_COMM_LOCAL;
  BindPool();
  Display_LvglLayoutComm();
  s_last_tick_ms = 1000U;
  Display_LvglUpdateComm();
  assert(strcmp(lv_label_get_text(s_row_labels[0]), "RX node / waiting") == 0);
  AssertLabelContains(s_page_info, "Actual CH N/A");
  s_framework_lab.radio.channel = s_comm_channels[1];
  s_framework_lab.radio.channel_known = 1U;
  s_framework_lab.crc_errors = 7U;
  s_framework_lab.rx_drops = 4U;

  s_framework_peer.node_id = 21U;
  s_framework_peer.identity_known = 1U;
  s_framework_peer.state = PX4LITE_REMOTE_NODE_ACTIVE;
  s_framework_peer.rx_frame_count = 36U;
  s_framework_peer.heartbeat_known = 1U;
  s_framework_peer.last_heartbeat_ms = 920U;
  s_framework_peer.rx_loss_rate_x10 = 125U;
  Display_LvglUpdateComm();
  assert(strcmp(lv_label_get_text(s_row_labels[0]), "RX node 21 / Receiving / Frames 36") == 0);
  AssertLabelContains(s_page_info, LORA_RADIO_T12S ? "Actual CH 5" : "Actual CH 26");
  AssertLabelContains(s_row_labels[1], "Peer heartbeat 80 ms ago");
  AssertLabelContains(s_row_labels[1], "Peer loss est. 12.5%");
  AssertLabelContains(s_row_labels[2], "CRC errors 7");
  AssertLabelContains(s_row_labels[2], "RX drops 4");

  s_framework_peer.id_conflict = 1U;
  Display_LvglUpdateComm();
  assert(strstr(lv_label_get_text(s_row_labels[0]), "ID CONFLICT") != NULL);
  AssertLabelContains(s_row_labels[1], "Peer heartbeat N/A");

  s_framework_peer.id_conflict = 0U;
  s_framework_peer.state = PX4LITE_REMOTE_NODE_STALE;
  Display_LvglUpdateComm();
  assert(strstr(lv_label_get_text(s_row_labels[0]), "STALE") != NULL);
}

/** @brief 保留发送和配置原有按钮，只在三个有效通信视图间轮换。 */
static void TestLoraControls(void)
{
  assert(UI_COMM_VIEW_COUNT == 3U);
  s_comm_view = UI_COMM_EXPERIMENT;
  BindPool();
  Display_LvglLayoutComm();
  assert(strcmp(lv_label_get_text(s_buttons[0].label), "Config >") == 0);
  assert(s_buttons[3].argument == PX4LITE_LAB_SEND);
  assert(s_buttons[4].argument == PX4LITE_LAB_START);
  assert(s_buttons[5].argument == PX4LITE_LAB_STOP);
  assert(s_buttons[6].action == UI_ACTION_RADIO_VIEW && s_buttons[6].argument == UI_RADIO_RUN);
  AssertLabelContains(s_buttons[6].label, "Lab >");

  s_comm_view = UI_COMM_CONFIG;
  BindPool();
  Display_LvglLayoutComm();
  assert(strcmp(lv_label_get_text(s_buttons[0].label), "Local >") == 0);
  assert(s_buttons[1].action == UI_ACTION_CHANNEL);
  assert(s_buttons[2].argument == PX4LITE_LAB_SAVE_NODE);
  assert(s_buttons[3].argument == PX4LITE_LAB_APPLY_CHANNEL);
  assert(s_buttons[4].argument == PX4LITE_LAB_RESTORE);
}

/** @brief 首次进入即拦截超限功率，读回变化原位更新，配置页复用同一批控件。 */
static void TestLoraPowerWarning(void)
{
  Px4Lite_LoRaConfig_t *radio = &s_framework_lab.radio;
  unsigned i;
  assert(Display_LvglSetPage(DISPLAY_HMI_PAGE_HIDDEN) == DISPLAY_OK);
  s_comm_view = UI_COMM_EXPERIMENT;
  BindPool();
  radio->channel_known = 1U;
  radio->tx_power_dbm = 30U;
  Display_LvglLayoutComm();
  AssertLabelContains(s_row_labels[4], "TX BLOCKED (30 dBm)");
  AssertLabelContains(s_row_labels[4], LORA_RADIO_T12S ? "4 dBm or less." : "21 dBm or less.");
  for (i = 0U; i < 6U; ++i) {
    assert(!!(s_buttons[i].obj->state & LV_STATE_DISABLED) == (i == 3U || i == 4U));
  }
  UiLabRequest(PX4LITE_LAB_SEND); UiLabRequest(PX4LITE_LAB_START);
  assert(!s_lab_requests);
  UiLabRequest(PX4LITE_LAB_STOP);
  assert(s_lab_requests == 1U && s_last_operation == PX4LITE_LAB_STOP);
  radio->tx_power_dbm = 24U;
  s_framework_lab.result = PX4LITE_LAB_POWER_LIMIT;
  Display_LvglUpdateComm();
  AssertLabelContains(s_page_info, "TX blocked");
  AssertLabelContains(s_row_labels[4], "24 dBm");
  AssertLabelContains(s_row_labels[2], "Queued(lab)");
  AssertLabelContains(s_row_labels[3], "RX(session)");
  radio->channel_known = 0U;
  Display_LvglUpdateComm();
  AssertLabelContains(s_row_labels[4], "Waiting for a valid power reading");
  assert(!strstr(lv_label_get_text(s_row_labels[4]), "24 dBm"));
  UiLabRequest(PX4LITE_LAB_START);
  assert(s_lab_requests == 1U);
  radio->tx_power_dbm = LORA_TX_MAX_DBM;
  radio->channel_known = 1U;
  s_framework_lab.result = PX4LITE_LAB_STOPPED;
  Display_LvglUpdateComm();
  assert(!lv_label_get_text(s_row_labels[4])[0]);
  assert(!((s_buttons[3].obj->state | s_buttons[4].obj->state) & LV_STATE_DISABLED));
  UiLabRequest(PX4LITE_LAB_SEND); UiLabRequest(PX4LITE_LAB_START);
  assert(s_lab_requests == 3U && s_last_operation == PX4LITE_LAB_START);
  radio->tx_power_dbm = 27U;
  Display_LvglUpdateComm();
  AssertLabelContains(s_row_labels[4], "27 dBm");
  s_comm_view = UI_COMM_CONFIG;
  s_button_used = s_label_used = 0U;
  Display_LvglLayoutComm();
  Display_LvglUpdateComm();
  assert(!strstr(lv_label_get_text(s_row_labels[4]), "TX BLOCKED"));
  for (i = 0U; i < s_button_used; ++i) { assert(!(s_buttons[i].obj->state & LV_STATE_DISABLED)); }
}

/** @brief 显示不匹配的实际配置；读回失效时移除旧值并显示重试原因。 */
static void TestLoraConfigReadback(void)
{
  Px4Lite_LoRaConfig_t *radio = &s_framework_lab.radio;
  assert(Display_LvglSetPage(DISPLAY_HMI_PAGE_HIDDEN) == DISPLAY_OK);
  s_comm_view = UI_COMM_CONFIG;
  BindPool();
  Display_LvglLayoutComm();

  memset(radio, 0, sizeof(*radio));
  radio->channel_known = 1U;
  radio->channel = s_comm_channels[1];
  radio->center_khz = LORA_RADIO_T12S ? 2425000U : 436125U;
  radio->uart_baud = 19200U;
  radio->uart_format = 2U;
  radio->air_bps = LORA_RADIO_T12S ? LORA_T12S_AIR_BPS : 2400U;
  radio->packet_bytes = 64U;
  radio->tx_power_dbm = LORA_RADIO_T12S ? 12U : 24U;
  radio->radio_address = 4660U;
  radio->net_id = 7U;
  radio->fixed_transmission = 1U;
  radio->result = 3U;
  Display_LvglUpdateComm();
  AssertLabelContains(s_page_info, "Profile mismatch");
#if LORA_RADIO_T12S
  AssertLabelContains(s_row_labels[3], "Actual CH 5 / 2425.000 MHz");
  AssertLabelContains(s_row_labels[4], "UART 19200 8E1 / Air 2000.0 kbps");
  AssertLabelContains(s_row_labels[5], "12 dBm");
  AssertLabelContains(s_row_labels[5], "Apply CH");
  AssertLabelContains(s_row_labels[6], "Addr 4660 / Fixed");
  assert(!strstr(lv_label_get_text(s_row_labels[5]), "Packet"));
  assert(!strstr(lv_label_get_text(s_row_labels[6]), "NETID"));
  UiLabRequest(PX4LITE_LAB_APPLY_CHANNEL);
  assert(s_last_operation == PX4LITE_LAB_APPLY_CHANNEL && s_last_lab_request.channel == s_comm_channels[s_comm_channel_index]);
#else
  AssertLabelContains(s_row_labels[3], "Actual CH 26 / 436.125 MHz");
  AssertLabelContains(s_row_labels[4], "UART 19200 8E1 / Air 2.4 kbps");
  AssertLabelContains(s_row_labels[5], "24 dBm / Packet 64 B");
  AssertLabelContains(s_row_labels[6], "Addr 4660 / NETID 7 / Fixed");
#endif

  radio->channel_known = 0U;
  radio->busy = 1U;
  radio->result = 1U;
  radio->completed_result = 4U;
  Display_LvglUpdateComm();
  AssertLabelContains(s_row_labels[3], "Actual CH N/A");
  AssertLabelContains(s_row_labels[3], "Busy");
  AssertLabelContains(s_row_labels[3], "Timeout");
  AssertLabelContains(s_row_labels[4], "N/A");
  assert(strcmp(lv_label_get_text(s_row_labels[5]), "") == 0);
  assert(strcmp(lv_label_get_text(s_row_labels[6]), "") == 0);
}

/** @brief 按当前可见动作检索，不依赖三枚可选页头按钮的实际数量。 */
static UiButton_t *RadioButton(UiAction_t action, uint16_t argument)
{
  unsigned i;
  for (i = UI_NAV_COUNT; i < s_button_used; ++i) {
    if (s_buttons[i].action == action && s_buttons[i].argument == argument) {
      assert(!(s_buttons[i].obj->flags & LV_OBJ_FLAG_HIDDEN));
      return &s_buttons[i];
    }
  }
  assert(0);
  return NULL;
}

/** @brief 运行真实布局阶段，验证复用池、页头和按钮几何，不把主导航当成专项控件。 */
static void RadioLayout(void)
{
  unsigned i, j;
  CompleteLayout();
  /* T12S 只有一个基准模式，设置页省去配置档位按钮。 */
  assert(s_button_used == UI_NAV_COUNT + 2U + !!PX4LITE_ENABLE_LOCAL_CAPTURE + 7U -
                          (LORA_RADIO_T12S && s_radio_view == UI_RADIO_SETUP));
  assert(s_button_used <= UI_BUTTON_COUNT && s_label_used <= UI_LABEL_COUNT);
  assert(!HasVisibleLabel("Active Alarms") && s_alarm_header != NULL);
  for (i = UI_NAV_COUNT; i < s_button_used; i++) {
    const lv_area_t *r = &s_buttons[i].obj->coords;
    if (r->y1 < 62) { continue; }
    assert(r->x1 >= 8 && r->x2 < 792 && r->y2 < 334 && r->y2 - r->y1 >= 39);
    for (j = UI_NAV_COUNT; j < i; j++) {
      const lv_area_t *p = &s_buttons[j].obj->coords;
      assert(r->x1 > p->x2 || r->x2 < p->x1 || r->y1 > p->y2 || r->y2 < p->y1);
    }
    for (j = 0U; j < s_label_used; ++j) {
      const lv_area_t *p = &s_labels[j]->coords;
      assert(r->x1 > p->x2 || r->x2 < p->x1 || r->y1 > p->y2 || r->y2 < p->y1);
    }
  }
}

/** @brief 触发生产专项分发函数，包括切页及只标脏的增量内容更新。 */
static void RadioClick(UiAction_t action, uint16_t argument)
{
  UiRadioClick(RadioButton(action, argument));
  if (s_layout_requested) { RadioLayout(); }
  else { Display_LvglUpdateComm(); }
}

/** @brief 核验草稿、真实读回、待校验和控制事件之间没有隐式发送或恢复。 */
static void TestRadioExperiment(void)
{
  Px4Lite_LoRaConfig_t *radio = &s_framework_lab.radio;
  Px4Lite_LabTest_t *test = &s_framework_lab.test;
  const uint8_t profile = LORA_RADIO_T12S ? PX4LITE_LAB_BASELINE : PX4LITE_LAB_PACKET_64;
  unsigned submitted;
  memset(&s_framework_lab, 0, sizeof(s_framework_lab));
  s_lab_requests = 0U;
  s_comm_view = UI_COMM_EXPERIMENT;
  s_framework_display.disabled_mask = 0U;
  ApplyDisplay();
  BindPool();
  assert(Display_LvglSetPage(DISPLAY_HMI_PAGE_HIDDEN) == DISPLAY_OK);
  RadioLayout();
  RadioClick(UI_ACTION_RADIO_VIEW, UI_RADIO_RUN);
  AssertLabelContains(s_page_info, "Normal");
  AssertLabelContains(s_row_labels[0], "A (1)");
  AssertLabelContains(s_row_labels[0], "96 B   /   2 s   /   100");
  AssertLabelContains(s_row_labels[4], "Waiting for a valid power");
  assert(RadioButton(UI_ACTION_RADIO_COMMAND, PX4LITE_LAB_TEST_START)->obj->state & LV_STATE_DISABLED);
  RadioClick(UI_ACTION_RADIO_COMMAND, PX4LITE_LAB_TEST_START);
  RadioClick(UI_ACTION_RADIO_VIEW, UI_RADIO_SETUP);
  RadioClick(UI_ACTION_RADIO_SETTING, UI_RADIO_TARGET);
  AssertLabelContains(RadioButton(UI_ACTION_RADIO_SETTING, UI_RADIO_TARGET)->label, "B (2)");
  RadioClick(UI_ACTION_RADIO_SETTING, UI_RADIO_TARGET);
  RadioClick(UI_ACTION_RADIO_SETTING, UI_RADIO_COUNT);
  RadioClick(UI_ACTION_RADIO_SETTING, UI_RADIO_COUNT);
  AssertLabelContains(RadioButton(UI_ACTION_RADIO_SETTING, UI_RADIO_COUNT)->label, "Count: 10");
  RadioClick(UI_ACTION_RADIO_SETTING, UI_RADIO_COUNT);
  AssertLabelContains(RadioButton(UI_ACTION_RADIO_SETTING, UI_RADIO_COUNT)->label, "Count: 50");
  RadioClick(UI_ACTION_RADIO_SETTING, UI_RADIO_COUNT);
  RadioClick(UI_ACTION_RADIO_SETTING, UI_RADIO_COUNT);
  AssertLabelContains(RadioButton(UI_ACTION_RADIO_SETTING, UI_RADIO_TARGET)->label, "Broadcast FFFF");
  AssertLabelContains(RadioButton(UI_ACTION_RADIO_SETTING, UI_RADIO_COUNT)->label, "Continuous");
#if LORA_RADIO_T12S
  for (unsigned i = UI_NAV_COUNT; i < s_button_used; ++i) {
    assert(s_buttons[i].action != UI_ACTION_RADIO_SETTING || s_buttons[i].argument != UI_RADIO_PROFILE);
  }
  RadioClick(UI_ACTION_RADIO_SETTING, UI_RADIO_LENGTH);
  AssertLabelContains(RadioButton(UI_ACTION_RADIO_SETTING, UI_RADIO_LENGTH)->label, "32 B");
  RadioClick(UI_ACTION_RADIO_SETTING, UI_RADIO_LENGTH);
  AssertLabelContains(RadioButton(UI_ACTION_RADIO_SETTING, UI_RADIO_LENGTH)->label, "64 B");
  RadioClick(UI_ACTION_RADIO_SETTING, UI_RADIO_LENGTH);
  AssertLabelContains(RadioButton(UI_ACTION_RADIO_SETTING, UI_RADIO_LENGTH)->label, "96 B");
#else
  RadioClick(UI_ACTION_RADIO_SETTING, UI_RADIO_PROFILE);
  RadioClick(UI_ACTION_RADIO_SETTING, UI_RADIO_LENGTH);
  RadioClick(UI_ACTION_RADIO_SETTING, UI_RADIO_INTERVAL);
  AssertLabelContains(RadioButton(UI_ACTION_RADIO_SETTING, UI_RADIO_PROFILE)->label, "LBT");
  AssertLabelContains(RadioButton(UI_ACTION_RADIO_SETTING, UI_RADIO_LENGTH)->label, "128 B");
  AssertLabelContains(RadioButton(UI_ACTION_RADIO_SETTING, UI_RADIO_INTERVAL)->label, "5 s");
  RadioClick(UI_ACTION_RADIO_SETTING, UI_RADIO_INTERVAL);
  RadioClick(UI_ACTION_RADIO_SETTING, UI_RADIO_LENGTH);
  AssertLabelContains(RadioButton(UI_ACTION_RADIO_SETTING, UI_RADIO_INTERVAL)->label, "1 s");
  AssertLabelContains(RadioButton(UI_ACTION_RADIO_SETTING, UI_RADIO_LENGTH)->label, "32 B");
  RadioClick(UI_ACTION_RADIO_SETTING, UI_RADIO_LENGTH);
  AssertLabelContains(RadioButton(UI_ACTION_RADIO_SETTING, UI_RADIO_LENGTH)->label, "64 B");
  RadioClick(UI_ACTION_RADIO_SETTING, UI_RADIO_PROFILE);
  RadioClick(UI_ACTION_RADIO_SETTING, UI_RADIO_LENGTH);
  RadioClick(UI_ACTION_RADIO_SETTING, UI_RADIO_INTERVAL);
  assert(RadioButton(UI_ACTION_RADIO_SETTING, UI_RADIO_LENGTH)->obj->state & LV_STATE_DISABLED);
  assert(RadioButton(UI_ACTION_RADIO_SETTING, UI_RADIO_INTERVAL)->obj->state & LV_STATE_DISABLED);
  AssertLabelContains(RadioButton(UI_ACTION_RADIO_SETTING, UI_RADIO_PROFILE)->label, "Air 4.8");
  AssertLabelContains(s_row_labels[5], "96 B and 2 s");
  RadioClick(UI_ACTION_RADIO_SETTING, UI_RADIO_PROFILE);
  AssertLabelContains(RadioButton(UI_ACTION_RADIO_SETTING, UI_RADIO_PROFILE)->label, "Packet 64");
#endif
  RadioClick(UI_ACTION_RADIO_VIEW, UI_RADIO_RUN);
  assert(!s_lab_requests);
  radio->channel_known = 1U; radio->channel = s_comm_channels[2]; radio->tx_power_dbm = LORA_TX_MAX_DBM;
  radio->air_bps = PX4LITE_LORA_AIR_RATE_BPS; radio->packet_bytes = LORA_RADIO_T12S ? 0U : 240U;
  RadioClick(UI_ACTION_RADIO_COMMAND, PX4LITE_LAB_TEST_APPLY);
  assert(s_lab_requests == 1U && s_last_operation == PX4LITE_LAB_TEST_APPLY);
  assert(s_last_lab_request.profile == profile && !s_last_lab_request.channel);
  AssertLabelContains(s_row_labels[2], "N/A");
  test->mode = PX4LITE_LAB_MODE_TEST; test->configuring = 1U;
  RadioClick(UI_ACTION_RADIO_COMMAND, PX4LITE_LAB_TEST_START);
  AssertLabelContains(s_page_info, "Verifying");
  assert(s_lab_requests == 1U);
  test->configuring = 0U; test->verified = 1U; test->profile = profile;
  radio->fixed_verified = radio->fixed_transmission = 1U;
  radio->test_profile = UINT8_MAX;
  RadioClick(UI_ACTION_RADIO_COMMAND, PX4LITE_LAB_TEST_START);
  assert(s_lab_requests == 1U);
  radio->test_profile = test->profile; radio->packet_bytes = LORA_RADIO_T12S ? 0U : 64U;
  radio->tx_power_dbm = 24U;
  RadioClick(UI_ACTION_RADIO_COMMAND, PX4LITE_LAB_TEST_START);
  AssertLabelContains(s_row_labels[1], "24 dBm");
  AssertLabelContains(s_row_labels[4], "TX blocked");
  radio->tx_power_dbm = LORA_TX_MAX_DBM; radio->channel = 28U;
  RadioClick(UI_ACTION_RADIO_COMMAND, PX4LITE_LAB_TEST_START);
  AssertLabelContains(s_row_labels[4], "classroom channel");
  assert(s_lab_requests == 1U);
  radio->channel = s_comm_channels[2];
  Display_LvglUpdateComm();
  AssertLabelContains(s_row_labels[1], LORA_RADIO_T12S ? "CH 8" : "CH 29");
  AssertLabelContains(s_row_labels[1], LORA_RADIO_T12S ? "Air 2000 kbps" : "Packet 64 B");
  assert(!(RadioButton(UI_ACTION_RADIO_COMMAND, PX4LITE_LAB_TEST_START)->obj->state & LV_STATE_DISABLED));
  RadioClick(UI_ACTION_RADIO_COMMAND, PX4LITE_LAB_TEST_START);
  assert(s_lab_requests == 2U && s_last_operation == PX4LITE_LAB_TEST_START);
  assert(s_last_lab_request.target == 0xFFFFU && s_last_lab_request.count == 0U && !s_last_lab_request.channel);
  assert(s_last_lab_request.interval_ms == 2000U && s_last_lab_request.length == 96U);
  test->running = 1U; test->round_id = 7U; test->queued = 5U; test->errors = 1U;
  Display_LvglUpdateComm();
  AssertLabelContains(s_row_labels[3], "Round 7   /   Queued 5   /   Errors 1");
  assert(RadioButton(UI_ACTION_RADIO_VIEW, UI_RADIO_SETUP)->obj->state & LV_STATE_DISABLED);
  RadioClick(UI_ACTION_RADIO_COMMAND, PX4LITE_LAB_TEST_STOP);
  assert(s_last_operation == PX4LITE_LAB_TEST_STOP);
  test->running = 0U; test->draining = 1U;
  RadioClick(UI_ACTION_RADIO_COMMAND, PX4LITE_LAB_SILENT);
  assert(s_last_operation == PX4LITE_LAB_SILENT);
  test->draining = 0U; test->mode = PX4LITE_LAB_MODE_SILENT; test->verified = 0U;
  submitted = s_lab_requests;
  RadioClick(UI_ACTION_RADIO_VIEW, UI_RADIO_CLOSED);
  AssertLabelContains(s_row_labels[4], "Silent");
  UiLabRequest(PX4LITE_LAB_START);
  assert(Display_LvglSetPage(DISPLAY_HMI_PAGE_DATA) == DISPLAY_OK);
  CompleteLayout();
  assert(Display_LvglSetPage(DISPLAY_HMI_PAGE_HIDDEN) == DISPLAY_OK);
  RadioLayout();
  RadioClick(UI_ACTION_RADIO_VIEW, UI_RADIO_RUN);
  assert(s_lab_requests == submitted);
  s_lab_rc = PX4LITE_BUSY;
  RadioClick(UI_ACTION_RADIO_COMMAND, PX4LITE_LAB_NORMAL);
  AssertLabelContains(s_row_labels[4], "Busy");
  s_lab_rc = PX4LITE_OK;
  submitted = s_lab_requests;
  RadioClick(UI_ACTION_RADIO_COMMAND, PX4LITE_LAB_NORMAL);
  assert(s_lab_requests == submitted + 1U && s_last_operation == PX4LITE_LAB_NORMAL);
  AssertLabelContains(s_page_info, "Silent");
  test->failed = 1U;
  Display_LvglUpdateComm();
  AssertLabelContains(s_row_labels[4], "failed");
  test->failed = 0U;
  test->mode = PX4LITE_LAB_MODE_NORMAL;
  radio->fixed_verified = radio->fixed_transmission = 0U;
  Display_LvglUpdateComm();
  AssertLabelContains(s_page_info, "Normal");
  assert(RadioButton(UI_ACTION_RADIO_COMMAND, PX4LITE_LAB_TEST_START)->obj->state & LV_STATE_DISABLED);
  s_framework_display.disabled_mask = (1UL << PX4LITE_MODULE_LORA);
  ApplyDisplay(); CompleteLayout();
  assert(!s_radio_view && UiExperimentPageClosed() && s_lab_requests == submitted + 1U);
  s_framework_display.disabled_mask = 0U;
  ApplyDisplay(); RadioLayout();
  assert(s_radio_view == UI_RADIO_CLOSED && s_lab_requests == submitted + 1U);
  memset(&s_framework_lab, 0, sizeof(s_framework_lab));
}

/** @brief 普通页只显示告警计数，自检和告警页仍展示最新详情。 */
static void TestAlarmsWithoutSummary(void)
{
  App_AlarmSnapshot_t alarms = {0};
  const uint32_t fault = ((uint32_t)PX4LITE_MODULE_SYSTEM << 16) | PX4LITE_FAULT_SYSTEM_TASK_LOST;
  assert(Display_LvglSetPage(DISPLAY_HMI_PAGE_AIRCRAFT) == DISPLAY_OK);
  CompleteLayout();
  assert(!HasVisibleLabel("Active Alarms"));
  assert(RadioButton(UI_ACTION_PAGE, DISPLAY_HMI_PAGE_ALARM) != NULL);
  Display_LvglSetAlarmSnapshot(&alarms, &fault, 1U);
  AssertLabelContains(s_alarm_header, "Alarms 1");
  assert(Display_LvglSetPage(DISPLAY_HMI_PAGE_SELF_CHECK) == DISPLAY_OK);
  CompleteLayout();
  assert(HasVisibleLabel("Active Alarms"));
  AssertLabelContains(s_row_labels[0], "TASK LOST");
  assert(Display_LvglSetPage(DISPLAY_HMI_PAGE_ALARM) == DISPLAY_OK);
  CompleteLayout();
  assert(HasVisibleLabel("Active Alarms"));
  AssertLabelContains(s_row_labels[0], "TASK LOST");
  Display_LvglSetAlarmSnapshot(&alarms, NULL, 0U);
  AssertLabelContains(s_alarm_header, "Alarms 0");
  AssertLabelContains(s_row_labels[0], "No active alarms");
  Display_LvglSetAlarmSnapshot(NULL, NULL, 0U);
  AssertLabelContains(s_alarm_header, "Alarms N/A");
  AssertLabelContains(s_row_labels[0], "N/A - unavailable");
}

/** @brief 周期读数先让未完成的刷新条带呈现，最多合并一个常规周期。 */
static void TestPeriodicReadoutCoalescing(void)
{
  const uint32_t due = 1000U;
  const uint32_t bound = BUSINESS_DISPLAY_REFRESH_PERIOD_MS;
  assert(!UiPeriodicReadoutDue(due - 1U, due, 0U));
  assert(UiPeriodicReadoutDue(due, due, 0U));
  assert(!UiPeriodicReadoutDue(due, due, 1U));
  assert(!UiPeriodicReadoutDue(due + bound - 1U, due, 1U));
  assert(UiPeriodicReadoutDue(due + bound, due, 1U));
  assert(UiPeriodicReadoutDue(due + 1U, due, 0U));
  assert(UiPeriodicReadoutDue(10U, UINT32_MAX - bound, 1U));
}

/** @brief 详情切换后按当前数据归属关闭，电机详情的控件继续可用。 */
static void TestDetailsModule(void)
{
  s_framework_display.disabled_mask = 0U;
  ApplyDisplay();
  assert(Display_SetHmiPage(DISPLAY_HMI_PAGE_AIRCRAFT) == DISPLAY_OK);
  assert(Display_SetHmiPage(DISPLAY_HMI_PAGE_DETAILS) == DISPLAY_OK);
  s_details_kind = UI_DETAILS_MOTOR;
  s_layout_requested = 0U;
  s_framework_display.disabled_mask = 1UL << PX4LITE_MODULE_IMU;
  ApplyDisplay();
  assert(UiMotorInputPage() && !UiExperimentPageClosed() && !s_layout_requested);

  s_details_kind = UI_DETAILS_GNSS;
  assert(!UiExperimentPageClosed());
  s_framework_display.disabled_mask |= 1UL << PX4LITE_MODULE_GNSS;
  ApplyDisplay();
  assert(UiExperimentPageClosed() && s_layout_requested);
  BindPool();
  Display_LvglLayoutClosedModule();
  assert(s_button_used == 1U && s_buttons[0].argument == PX4LITE_MODULE_GNSS);
}

/** @brief 关闭命令不切页时，原来没有本地导航的两个模块仍可从自检进入。 */
static void TestClosedModuleShortcuts(void)
{
  assert(Display_LvglSetPage(DISPLAY_HMI_PAGE_SELF_CHECK) == DISPLAY_OK);
  s_framework_display.disabled_mask = 0U;
  ApplyDisplay();
  BindPool();
  Display_LvglLayoutSelfCheck();
  assert(s_button_used == 2U);

  s_layout_requested = 0U;
  s_framework_display.disabled_mask = (1UL << PX4LITE_MODULE_BARO) | (1UL << PX4LITE_MODULE_REMOTE_ID);
  ApplyDisplay();
  assert(s_layout_requested && s_current_lvgl_page == DISPLAY_HMI_PAGE_SELF_CHECK);
  BindPool();
  Display_LvglLayoutSelfCheck();
  assert(s_button_used == 4U);
  assert(s_buttons[0].action == UI_ACTION_PAGE && s_buttons[0].argument == DISPLAY_HMI_PAGE_BARO);
  assert(s_buttons[1].action == UI_ACTION_PAGE && s_buttons[1].argument == DISPLAY_HMI_PAGE_REMOTE_ID);
}

/** @brief 气压各量和 Remote ID 本机提交统计使用各自的值和可用条件。 */
static void TestBaroAndRemoteIdReadings(void)
{
  s_framework_display.disabled_mask = 0U;
  ApplyDisplay();
  assert(Display_LvglSetPage(DISPLAY_HMI_PAGE_BARO) == DISPLAY_OK);
  BindPool();
  s_last_tick_ms = 1000U;
  s_framework_status.last_valid_ms = 875U;
  (void)Display_LvglSetValue(DISPLAY_HMI_VAR_PRESSURE, 101325U);
  (void)Display_LvglSetValue(DISPLAY_HMI_VAR_TEMPERATURE, 250U);
  (void)Display_LvglSetValue(DISPLAY_HMI_VAR_HUMIDITY, 458U);
  Display_LvglLayoutExperimentModule(PX4LITE_MODULE_BARO);
  assert(s_value_slots[DISPLAY_HMI_VAR_HUMIDITY].label != NULL);
  assert(strstr(s_value_slots[DISPLAY_HMI_VAR_PRESSURE].text, "101325") != NULL);
  assert(strcmp(s_value_slots[DISPLAY_HMI_VAR_TEMPERATURE].text, "25.0C") == 0);
  assert(strcmp(s_value_slots[DISPLAY_HMI_VAR_HUMIDITY].text, "45.8%") == 0);
  Display_LvglUpdateExperimentModule(PX4LITE_MODULE_BARO);
  AssertLabelContains(s_page_info, "ONLINE");
  AssertLabelContains(s_row_labels[0], "Sample age 125 ms");
  (void)Display_LvglInvalidateValue(DISPLAY_HMI_VAR_PRESSURE);
  Display_LvglUpdateExperimentModule(PX4LITE_MODULE_BARO);
  AssertLabelContains(s_row_labels[0], "N/A");

  assert(Display_LvglSetPage(DISPLAY_HMI_PAGE_REMOTE_ID) == DISPLAY_OK);
  BindPool();
  s_framework_display.remote_id_submitted_count = 23U;
  s_framework_status.last_valid_ms = 920U;
  s_framework_status.error_count = 7U;
  s_framework_status.drop_count = 3U;
  ApplyDisplay();
  Display_LvglLayoutExperimentModule(PX4LITE_MODULE_REMOTE_ID);
  Display_LvglUpdateExperimentModule(PX4LITE_MODULE_REMOTE_ID);
  AssertLabelContains(s_page_info, "ONLINE");
  assert(s_row_labels[0] != NULL);
  assert(strcmp(lv_label_get_text(s_row_labels[0]), "23") == 0);
  AssertLabelContains(s_row_labels[1], "TX errors: 7");
  AssertLabelContains(s_row_labels[1], "DMA busy: 3");
  AssertLabelContains(s_row_labels[2], "Last submit");
  AssertLabelContains(s_row_labels[2], "80 ms");
  AssertLabelContains(s_row_labels[3], "DCDW-001");
  s_framework_display.remote_id_submitted_count = 0U;
  ApplyDisplay();
  Display_LvglUpdateExperimentModule(PX4LITE_MODULE_REMOTE_ID);
  AssertLabelContains(s_row_labels[2], "N/A");
}

/** @brief 航迹角的有效零值与定位、航迹各自过期分开。 */
static void TestGnssReadings(void)
{
  assert(Display_LvglSetPage(DISPLAY_HMI_PAGE_DATA) == DISPLAY_OK);
  BindPool();
  s_last_tick_ms = 1000U;
  s_framework_gnss.valid_mask = PX4LITE_GNSS_VALID_POSITION | PX4LITE_GNSS_VALID_VELOCITY;
  s_framework_gnss.last_rx_ms = 980U;
  s_framework_gnss.position_update_ms = 920U;
  s_framework_gnss.velocity_update_ms = 950U;
  s_framework_gnss.heading_deg100 = 0U;
  Display_LvglLayoutGnss();
  Display_LvglUpdateExperimentModule(PX4LITE_MODULE_GNSS);
  AssertLabelContains(s_page_info, "ONLINE");
  AssertLabelContains(s_row_labels[0], "Position age 80 ms");
  AssertLabelContains(s_row_labels[1], "Course 0.00 deg");

  s_last_tick_ms = 2450U;
  s_framework_gnss.last_rx_ms = s_last_tick_ms;
  Display_LvglUpdateExperimentModule(PX4LITE_MODULE_GNSS);
  AssertLabelContains(s_row_labels[0], "N/A");
  AssertLabelContains(s_row_labels[1], "Course 0.00 deg");
  s_last_tick_ms++;
  Display_LvglUpdateExperimentModule(PX4LITE_MODULE_GNSS);
  AssertLabelContains(s_row_labels[1], "N/A");
}

/** @brief 六轴读数随现有冻结开关暂停，恢复后超龄数据不得当作当前读数。 */
static void TestImuReadings(void)
{
  assert(Display_LvglSetPage(DISPLAY_HMI_PAGE_AIRCRAFT) == DISPLAY_OK);
  BindPool();
  s_last_tick_ms = 1000U;
  s_framework_imu.header.valid = 1U;
  s_framework_imu.header.sample_time_ms = 975U;
  s_framework_imu.accel_mg[0] = -125;
  s_framework_imu.accel_mg[2] = 998;
  s_framework_imu.gyro_mdps[0] = 250;
  s_framework_imu.gyro_mdps[2] = -800;
  s_framework_imu.sample_period_us = 10000U;
  Display_LvglLayoutAttitude();
  Display_LvglUpdateExperimentModule(PX4LITE_MODULE_IMU);
  AssertLabelContains(s_page_info, "ONLINE");
  AssertLabelContains(s_row_labels[0], "Accel mg");
  AssertLabelContains(s_row_labels[0], "-125");
  AssertLabelContains(s_row_labels[1], "Gyro mdps");
  AssertLabelContains(s_row_labels[1], "-800");
  AssertLabelContains(s_row_labels[2], "Sample age 25 ms");
  AssertLabelContains(s_row_labels[2], "Interval 10000 us");

  s_observation_frozen = 1U;
  s_last_tick_ms += PX4LITE_IMU_MAX_AGE_MS;
  Display_LvglUpdateExperimentModule(PX4LITE_MODULE_IMU);
  AssertLabelContains(s_row_labels[0], "-125");
  AssertLabelContains(s_row_labels[1], "-800");
  s_observation_frozen = 0U;
  Display_LvglUpdateExperimentModule(PX4LITE_MODULE_IMU);
  AssertLabelContains(s_row_labels[0], "N/A");
  AssertLabelContains(s_row_labels[1], "N/A");
}

/** @brief 同时检查默认裁剪版和另带 Inspect 按钮的满池布局。 */
static void TestLocalPageSelection(void)
{
  assert(Display_LvglSetPage(DISPLAY_HMI_PAGE_SERIAL) == DISPLAY_OK);
#if PX4LITE_ENABLE_LOCAL_CAPTURE
  assert(Display_LvglSetPage(DISPLAY_HMI_PAGE_NMEA) == DISPLAY_OK);
  assert(Display_LvglSetPage(DISPLAY_HMI_PAGE_INSPECTOR) == DISPLAY_OK);
  assert(Display_LvglSetPage(DISPLAY_HMI_PAGE_SERIAL) == DISPLAY_OK);
#else
  assert(Display_LvglSetPage(DISPLAY_HMI_PAGE_NMEA) == DISPLAY_ERROR);
  assert(Display_LvglSetPage(DISPLAY_HMI_PAGE_INSPECTOR) == DISPLAY_ERROR);
#endif
  assert(Display_LvglSetPage(DISPLAY_HMI_PAGE_OBSERVE) == DISPLAY_ERROR);
  assert(Display_LvglSetPage(DISPLAY_HMI_PAGE_EVENT_HISTORY) == DISPLAY_ERROR);
  assert(s_current_lvgl_page == DISPLAY_HMI_PAGE_SERIAL);
  assert(Display_LvglSetPage(DISPLAY_HMI_PAGE_RECORD) == DISPLAY_OK);
}

/** @brief 真实按钮请求及详情子页复用池。触摸后按生产节奏重排或增量刷新。 */
static void ImuClick(UiAction_t action, uint16_t argument)
{
  unsigned i, j;
  UiButton_t *button = RadioButton(action, argument);
  assert(!(button->obj->state & LV_STATE_DISABLED));
  UiImuClick(button);
  if (s_layout_requested) { CompleteLayout(); }
  else { UiImuRefresh(); }
  if (!s_imu_view) { return; }
  assert(s_button_used == UI_NAV_COUNT + 3U + (s_imu_view == UI_IMU_CONFIRM ? 2U :
         (s_imu_view == UI_IMU_REVIEW || s_imu_view == UI_IMU_REVIEW_ANGLES) ? 4U : 7U));
  assert(s_button_used <= UI_BUTTON_COUNT && s_label_used <= UI_LABEL_COUNT);
  assert(!HasVisibleLabel("Active Alarms") && s_alarm_header != NULL);
  for (i = UI_NAV_COUNT + 3U; i < s_button_used; ++i) {
    const lv_area_t *r = &s_buttons[i].obj->coords;
    assert(r->x1 >= 8 && r->x2 < 792 && r->y1 >= 62 && r->y2 < 424 && r->y2-r->y1 >= 39);
    for (j = UI_NAV_COUNT; j < i; ++j) {
      const lv_area_t *p = &s_buttons[j].obj->coords;
      assert(r->x1 > p->x2 || r->x2 < p->x1 || r->y1 > p->y2 || r->y2 < p->y1);
    }
    for (j = 0U; j < s_label_used; ++j) {
      const lv_area_t *p = &s_labels[j]->coords;
      assert(r->x1 > p->x2 || r->x2 < p->x1 || r->y1 > p->y2 || r->y2 < p->y1);
    }
  }
}

/** @brief 验证延时共用、锁存跨页、参数互斥、无效帧清屏和测量后八组数据浏览。 */
static void TestImuTools(void)
{
  unsigned i;
  Px4Lite_ImuLabView_t *v = &s_framework_imu_lab;
  BindPool();
  s_framework_display.disabled_mask = 0U;
  ApplyDisplay();
  assert(Display_SetHmiPage(DISPLAY_HMI_PAGE_AIRCRAFT) == DISPLAY_OK);
  assert(Display_SetHmiPage(DISPLAY_HMI_PAGE_DETAILS) == DISPLAY_OK);
  CompleteLayout();
  assert(!s_imu_view && !s_imu_requests);
  v->tau_ms = v->frame.tau_ms = 490U;
  v->frame.sequence = 725U;
  v->frame.accel[2] = 998.0f;
  v->frame.valid = 1U;
  ImuClick(UI_ACTION_IMU_VIEW, UI_IMU_DATA);
  AssertLabelContains(s_row_labels[2], "998");
  ImuClick(UI_ACTION_IMU_TOOL, UI_IMU_DELAY);
  ImuClick(UI_ACTION_IMU_TOOL, IMULAB_LATCH);
  assert(s_imu_requests == 1U && s_imu_request.action == IMULAB_LATCH && s_imu_request.delay_s == 3U);
  v->latch_pending = 1U;
  v->remaining_ms = 2000U;
  UiImuRefresh();
  AssertLabelContains(s_row_labels[0], "Hold in 2.0 s");
  v->latch_pending = 0U;
  v->held = 1U;
  ImuClick(UI_ACTION_IMU_VIEW, UI_IMU_ANGLES);
  AssertLabelContains(s_page_info, "HOLD");
  AssertLabelContains(s_row_labels[1], "#725");
  assert(RadioButton(UI_ACTION_IMU_TOOL, IMULAB_TAU)->obj->state & LV_STATE_DISABLED);
  ImuClick(UI_ACTION_IMU_TOOL, IMULAB_LIVE);
  assert(s_imu_request.action == IMULAB_LIVE);
  v->held = 0U;
  UiImuRefresh();
  ImuClick(UI_ACTION_IMU_TOOL, IMULAB_TAU);
  assert(s_imu_request.action == IMULAB_TAU && s_imu_request.tau_ms == 1000U);
  ImuClick(UI_ACTION_IMU_TOOL, UI_IMU_DEFAULT);
  assert(s_imu_request.action == IMULAB_TAU && s_imu_request.tau_ms == 490U);
  ImuClick(UI_ACTION_IMU_TOOL, IMULAB_INIT);
  assert(s_imu_request.action == IMULAB_INIT);
  ImuClick(UI_ACTION_IMU_VIEW, UI_IMU_STATS);
  ImuClick(UI_ACTION_IMU_TOOL, UI_IMU_TIME);
  ImuClick(UI_ACTION_IMU_TOOL, IMULAB_START);
  assert(s_imu_request.action == IMULAB_START && s_imu_request.duration_s == 30U && s_imu_request.delay_s == 3U);
  v->phase = IMULAB_WAIT;
  UiImuRefresh();
  AssertLabelContains(s_row_labels[0], "Start in");
  assert(RadioButton(UI_ACTION_IMU_TOOL, IMULAB_START)->obj->state & LV_STATE_DISABLED);
  v->phase = IMULAB_RUNNING;
  v->count = 300U;
  v->elapsed_ms = 2990U;
  v->stat[0].max_dev = 2.5f;
  v->travel[1] = 120.0f;
  UiImuRefresh();
  AssertLabelContains(s_row_labels[0], "2.990 s");
  AssertLabelContains(s_row_labels[2], "2.500");
  ImuClick(UI_ACTION_IMU_TOOL, IMULAB_STOP);
  assert(s_imu_request.action == IMULAB_STOP);
  v->phase = IMULAB_PARTIAL;
  v->partial = 1U;
  v->measured_tau_ms = 1000U;
  for (i = 1U; i <= IMULAB_GROUPS; ++i) {
    ImuClick(UI_ACTION_IMU_TOOL, UI_IMU_GROUP);
    assert(s_imu_read_group == (i < IMULAB_GROUPS ? i : IMULAB_CORR));
    AssertLabelContains(s_row_labels[0], "PARTIAL");
    if (i == IMULAB_FUSION) {
      AssertLabelContains(s_row_labels[5], "Measured tau 1000 ms");
      AssertLabelContains(s_row_labels[5], "Current setting 490 ms");
    }
  }
  AssertLabelContains(s_row_labels[3], "120.000");
  v->end_reason = IMULAB_END_TIMEOUT;
  UiImuRefresh();
  AssertLabelContains(s_row_labels[7], "over 200 ms");
  v->end_reason = IMULAB_END_NONE;
  v->phase = IMULAB_DONE;
  v->gap_count = 2U;
  v->max_interval_ms = 40U;
  UiImuRefresh();
  AssertLabelContains(s_row_labels[0], "Done / gaps");
  AssertLabelContains(s_row_labels[7], "Gaps 2 / max interval 40 ms");
  assert(s_imu_requests == 7U);
  ImuClick(UI_ACTION_IMU_TOOL, IMULAB_CLEAR);
  assert(s_imu_request.action == IMULAB_CLEAR);
  v->frame.valid = 0U;
  ImuClick(UI_ACTION_IMU_VIEW, UI_IMU_DATA);
  AssertLabelContains(s_row_labels[1], "No fresh");
  assert(lv_label_get_text(s_row_labels[2])[0] == 0);
  assert(UiImuParent() == UI_IMU_CLOSED && s_imu_requests == 8U);
  s_framework_display.disabled_mask = 1UL << PX4LITE_MODULE_IMU;
  ApplyDisplay();
  assert(!s_imu_view && UiExperimentPageClosed() && s_imu_requests == 8U);
}

/** @brief 手动/定时追加、只读表格、选中帧跨视图、清空二次确认及模块隔离。 */
static void TestImuRecords(void)
{
  Px4Lite_ImuLabView_t *v = &s_framework_imu_lab;
  unsigned i, baseline, reads;
  memset(v, 0, sizeof(*v));
  BindPool();
  s_framework_display.disabled_mask = 0U;
  ApplyDisplay();
  assert(Display_SetHmiPage(DISPLAY_HMI_PAGE_AIRCRAFT) == DISPLAY_OK);
  assert(Display_SetHmiPage(DISPLAY_HMI_PAGE_DETAILS) == DISPLAY_OK);
  CompleteLayout();
  AssertLabelContains(RadioButton(UI_ACTION_IMU_VIEW, UI_IMU_DATA)->label, "Measurement");
  v->frame.valid = v->held = 1U;
  v->phase = IMULAB_RUNNING;
  v->count = 500U;
  v->frame.sequence = 901U;
  ImuClick(UI_ACTION_IMU_VIEW, UI_IMU_DATA);
  AssertLabelContains(s_page_info, "Sensor Data");
  ImuClick(UI_ACTION_IMU_VIEW, UI_IMU_RECORDS);
  assert(UiImuParent() == UI_IMU_DATA && !s_imu_record_reads);
  assert(RadioButton(UI_ACTION_IMU_VIEW, UI_IMU_REVIEW)->obj->state & LV_STATE_DISABLED);
  assert(RadioButton(UI_ACTION_IMU_TOOL, UI_IMU_NEXT_PAGE)->obj->state & LV_STATE_DISABLED);
  ImuClick(UI_ACTION_IMU_TOOL, UI_IMU_SAVE_ONE);
  assert(s_imu_request.action == IMULAB_RECORD && s_imu_request.samples == 1U && s_imu_request.delay_s == 0U);
  v->record_count = 1U;
  UiImuRefresh();
  AssertLabelContains(s_row_labels[2], "1234567000");
  AssertLabelContains(s_labels[s_record_first_cell + 3U], "12");
  assert(s_imu_record_reads == 1U);
  UiImuRefresh();
  assert(s_imu_record_reads == 1U);
  ImuClick(UI_ACTION_IMU_VIEW, UI_IMU_SETUP);
  assert(UiImuParent() == UI_IMU_RECORDS);
  ImuClick(UI_ACTION_IMU_TOOL, UI_IMU_REC_DELAY);
  ImuClick(UI_ACTION_IMU_TOOL, IMULAB_RECORD);
  assert(s_imu_request.delay_s == 3U && s_imu_request.samples == 1U);
  for (i = 0U; i < 6U; ++i) { ImuClick(UI_ACTION_IMU_TOOL, UI_IMU_INTERVAL); }
  for (i = 0U; i < 8U; ++i) { ImuClick(UI_ACTION_IMU_TOOL, UI_IMU_SAMPLES); }
  AssertLabelContains(RadioButton(UI_ACTION_IMU_TOOL, IMULAB_RECORD)->label, "Start");
  ImuClick(UI_ACTION_IMU_TOOL, IMULAB_RECORD);
  assert(s_imu_request.samples == 9U && s_imu_request.interval_s == 60U && s_imu_request.delay_s == 3U);
  v->record_phase = IMULAB_WAIT;
  v->record_remaining_ms = 2700U;
  v->record_target = 10U;
  v->record_interval_s = 60U;
  UiImuRefresh();
  AssertLabelContains(s_row_labels[0], "Next in 2.7 s");
  assert(RadioButton(UI_ACTION_IMU_VIEW, UI_IMU_CONFIRM)->obj->state & LV_STATE_DISABLED);
  assert(RadioButton(UI_ACTION_IMU_TOOL, UI_IMU_SAMPLES)->obj->state & LV_STATE_DISABLED);
  v->record_phase = IMULAB_RUNNING;
  ImuClick(UI_ACTION_IMU_TOOL, IMULAB_RECORD_STOP);
  assert(s_imu_request.action == IMULAB_RECORD_STOP);
  v->record_phase = IMULAB_DONE;
  v->record_count = 10U;
  UiImuRefresh();
  assert(RadioButton(UI_ACTION_IMU_TOOL, IMULAB_RECORD)->obj->state & LV_STATE_DISABLED);
  ImuClick(UI_ACTION_IMU_TOOL, UI_IMU_SAMPLES);
  assert(s_record_samples == 10U);
  ImuClick(UI_ACTION_IMU_TOOL, UI_IMU_SAMPLES);
  assert(s_record_samples == 1U);
  reads = s_imu_record_reads;
  ImuClick(UI_ACTION_IMU_VIEW, UI_IMU_RECORDS);
  assert(s_imu_record_reads - reads == 5U && s_label_used < UI_LABEL_COUNT);
  assert(RadioButton(UI_ACTION_IMU_TOOL, UI_IMU_SAVE_ONE)->obj->state & LV_STATE_DISABLED);
  AssertLabelContains(s_row_labels[6], "1234567004");
  ImuClick(UI_ACTION_IMU_TOOL, UI_IMU_NEXT_PAGE);
  AssertLabelContains(s_row_labels[2], "> 06");
  assert(RadioButton(UI_ACTION_IMU_TOOL, UI_IMU_NEXT_PAGE)->obj->state & LV_STATE_DISABLED);
  ImuClick(UI_ACTION_IMU_TOOL, UI_IMU_FIELD);
  AssertLabelContains(s_labels[s_record_first_cell+3U], "5.125");
  ImuClick(UI_ACTION_IMU_TOOL, UI_IMU_SELECT);
  AssertLabelContains(s_row_labels[3], "> 07");
  ImuClick(UI_ACTION_IMU_VIEW, UI_IMU_REVIEW);
  AssertLabelContains(s_page_info, "Record 7/10");
  AssertLabelContains(s_row_labels[1], "#1006");
  AssertLabelContains(s_row_labels[1], "23.50 C");
  AssertLabelContains(s_row_labels[1], "MANUAL applied");
  ImuClick(UI_ACTION_IMU_VIEW, UI_IMU_REVIEW_ANGLES);
  AssertLabelContains(s_row_labels[1], "MANUAL applied");
  AssertLabelContains(s_row_labels[4], "16.50");
  ImuClick(UI_ACTION_IMU_TOOL, UI_IMU_NEXT);
  AssertLabelContains(s_row_labels[1], "#1007");
  ImuClick(UI_ACTION_IMU_TOOL, UI_IMU_PREV);
  s_imu_bad_record = 6;
  ImuClick(UI_ACTION_IMU_VIEW, UI_IMU_RECORDS);
  AssertLabelContains(s_row_labels[3], "N/A");
  assert(!lv_label_get_text(s_labels[s_record_first_cell+6U])[0]);
  s_imu_bad_record = -1;
  UiImuRefresh();
  AssertLabelContains(s_row_labels[3], "1234567006");
  ImuClick(UI_ACTION_IMU_TOOL, UI_IMU_PREV_PAGE);
  AssertLabelContains(s_row_labels[2], "> 01");
  ImuClick(UI_ACTION_IMU_VIEW, UI_IMU_SETUP);
  baseline = s_imu_requests;
  ImuClick(UI_ACTION_IMU_VIEW, UI_IMU_CONFIRM);
  assert(UiImuParent() == UI_IMU_SETUP);
  AssertLabelContains(s_row_labels[4], "unaffected");
  ImuClick(UI_ACTION_IMU_VIEW, UI_IMU_SETUP);
  assert(s_imu_requests == baseline);
  ImuClick(UI_ACTION_IMU_VIEW, UI_IMU_CONFIRM);
  ImuClick(UI_ACTION_IMU_TOOL, IMULAB_RECORD_CLEAR);
  assert(s_imu_requests == baseline + 1U && s_imu_request.action == IMULAB_RECORD_CLEAR);
  v->record_count = 0U;
  UiImuRefresh();
  assert(!lv_label_get_text(s_labels[s_record_first_cell+3U])[0]);
  ImuClick(UI_ACTION_IMU_VIEW, UI_IMU_SETUP);
  ImuClick(UI_ACTION_IMU_VIEW, UI_IMU_RECORDS);
  s_imu_view = UiImuParent();
  s_layout_requested = 1U;
  CompleteLayout();
  AssertLabelContains(s_page_info, "HOLD");
  AssertLabelContains(s_row_labels[1], "#901");
  AssertLabelContains(s_row_labels[0], "500 samples");
  assert(Display_SetHmiPage(DISPLAY_HMI_PAGE_DETAILS) == DISPLAY_OK);
  CompleteLayout();
  assert(!s_imu_view && s_imu_requests == baseline + 1U);
  for (i = UI_NAV_COUNT; i < s_button_used; ++i) { assert(!(s_buttons[i].obj->state & LV_STATE_DISABLED)); }
}

/** @brief 校准、延时、采集与统计的互斥状态不能由显示端绕过，历史显示使用帧内模式。 */
static void TestBiasMode(void)
{
  UiButton_t *bias, *mode;
  char text[DISPLAY_LVGL_VALUE_TEXT_LEN];
  Px4Lite_ImuLabView_t *v = &s_framework_imu_lab;
  memset(v, 0, sizeof(*v));
  BindPool();
  s_framework_display.disabled_mask = 0U;
  ApplyDisplay();
  s_bias_status.measurement_valid = 1U;
  s_bias_status.bias_mode = PX4LITE_BIAS_AUTO;
  s_bias_status.action = PX4LITE_ATTITUDE_ACTION_BIAS;
  s_bias_status.auto_calibrating = 1U;
  s_bias_status.phase = PX4LITE_ATTITUDE_COLLECTING;
  s_bias_status.progress = 51U;
  assert(Display_SetHmiPage(DISPLAY_HMI_PAGE_AIRCRAFT) == DISPLAY_OK);
  CompleteLayout();
  bias = RadioButton(UI_ACTION_ATTITUDE, PX4LITE_ATTITUDE_ACTION_BIAS);
  assert(bias->obj->state & LV_STATE_DISABLED);
  UiAttitudeClick(PX4LITE_ATTITUDE_ACTION_BIAS);
  assert(s_bias_calls == 0U);
  AssertLabelContains(s_row_labels[3], "AUTO / calibrating");
  s_bias_status.auto_calibrating = 0U;
  s_bias_status.phase = PX4LITE_ATTITUDE_FAILED;
  UiBiasRefresh();
  assert(!(bias->obj->state & LV_STATE_DISABLED));
  AssertLabelContains(s_row_labels[3], "not set");
  UiAttitudeClick(PX4LITE_ATTITUDE_ACTION_BIAS);
  assert(s_bias_calls == 1U && s_last_bias_action == PX4LITE_ATTITUDE_ACTION_BIAS);
  s_bias_status.bias_mode = PX4LITE_BIAS_OFF;
  s_bias_status.phase = PX4LITE_ATTITUDE_SUCCEEDED;
  UiBiasRefresh();
  assert(bias->obj->state & LV_STATE_DISABLED);
  UiAttitudeClick(PX4LITE_ATTITUDE_ACTION_BIAS);
  assert(s_bias_calls == 1U);
  UiAttitudeClick(PX4LITE_ATTITUDE_ACTION_ZERO);
  UiAttitudeClick(PX4LITE_ATTITUDE_ACTION_RESTORE);
  assert(s_bias_calls == 3U && s_last_bias_action == PX4LITE_ATTITUDE_ACTION_RESTORE);
  s_bias_status.bias_mode = PX4LITE_BIAS_MANUAL;
  s_bias_status.bias_valid = 1U;
  s_bias_status.bias_locked = 1U;
  s_observation_frozen = 1U;
  Display_LvglUpdateExperimentModule(PX4LITE_MODULE_IMU);
  AssertLabelContains(s_row_labels[3], "MANUAL / applied / locked");
  UiAttitudeClick(PX4LITE_ATTITUDE_ACTION_BIAS);
  assert(s_bias_calls == 3U && (bias->obj->state & LV_STATE_DISABLED));
  s_observation_frozen = 0U;
  s_values[DISPLAY_HMI_VAR_ATTITUDE_ACTION] = PX4LITE_ATTITUDE_ACTION_MODE;
  Display_LvglFormatAttitudePhase(text, PX4LITE_ATTITUDE_SUCCEEDED);
  assert(!strcmp(text, "Bias mode changed"));
  assert(Display_SetHmiPage(DISPLAY_HMI_PAGE_DETAILS) == DISPLAY_OK);
  CompleteLayout();
  v->frame.valid = v->held = 1U;
  v->frame.bias_mode = PX4LITE_BIAS_OFF;
  ImuClick(UI_ACTION_IMU_VIEW, UI_IMU_DATA);
  mode = RadioButton(UI_ACTION_ATTITUDE, PX4LITE_ATTITUDE_ACTION_MODE);
  AssertLabelContains(mode->label, "Bias MANUAL >");
  AssertLabelContains(s_row_labels[1], "OFF raw");
  assert(mode->obj->state & LV_STATE_DISABLED);
  UiAttitudeClick(PX4LITE_ATTITUDE_ACTION_MODE);
  assert(s_bias_calls == 3U);
  s_bias_status.bias_locked = 0U;
  UiImuRefresh();
  assert(!(mode->obj->state & LV_STATE_DISABLED));
  UiAttitudeClick(PX4LITE_ATTITUDE_ACTION_MODE);
  assert(s_bias_calls == 4U && s_last_bias_action == PX4LITE_ATTITUDE_ACTION_MODE);
  s_bias_status.bias_mode = PX4LITE_BIAS_AUTO;
  s_bias_status.auto_calibrating = 1U;
  s_bias_status.bias_valid = 0U;
  s_bias_status.phase = PX4LITE_ATTITUDE_COLLECTING;
  UiImuRefresh();
  AssertLabelContains(mode->label, "Bias AUTO >");
  AssertLabelContains(s_row_labels[7], "keep still   51%");
  assert(mode->obj->state & LV_STATE_DISABLED);
  assert(RadioButton(UI_ACTION_IMU_TOOL, IMULAB_LATCH)->obj->state & LV_STATE_DISABLED);
  ImuClick(UI_ACTION_IMU_VIEW, UI_IMU_STATS);
  assert(RadioButton(UI_ACTION_IMU_TOOL, IMULAB_START)->obj->state & LV_STATE_DISABLED);
  ImuClick(UI_ACTION_IMU_VIEW, UI_IMU_DATA);
  v->record_count = 1U;
  ImuClick(UI_ACTION_IMU_VIEW, UI_IMU_RECORDS);
  assert(RadioButton(UI_ACTION_IMU_TOOL, UI_IMU_SAVE_ONE)->obj->state & LV_STATE_DISABLED);
  ImuClick(UI_ACTION_IMU_VIEW, UI_IMU_REVIEW);
  AssertLabelContains(s_row_labels[1], "MANUAL applied");
  ImuClick(UI_ACTION_IMU_VIEW, UI_IMU_RECORDS);
  ImuClick(UI_ACTION_IMU_VIEW, UI_IMU_SETUP);
  assert(RadioButton(UI_ACTION_IMU_TOOL, IMULAB_RECORD)->obj->state & LV_STATE_DISABLED);
  ImuClick(UI_ACTION_IMU_VIEW, UI_IMU_RECORDS);
  s_imu_view = UiImuParent();
  s_layout_requested = 1U;
  CompleteLayout();
  s_bias_status.auto_calibrating = 0U;
  s_bias_status.phase = PX4LITE_ATTITUDE_FAILED;
  UiImuRefresh();
  AssertLabelContains(s_row_labels[7], "AUTO calibration failed");
  s_bias_status.bias_mode = PX4LITE_BIAS_OFF;
  s_bias_status.phase = PX4LITE_ATTITUDE_IDLE;
  UiImuRefresh();
  AssertLabelContains(RadioButton(UI_ACTION_ATTITUDE, PX4LITE_ATTITUDE_ACTION_MODE)->label, "Bias OFF >");
  s_bias_status.measurement_valid = 0U;
  UiImuRefresh();
  assert(RadioButton(UI_ACTION_ATTITUDE, PX4LITE_ATTITUDE_ACTION_MODE)->obj->state & LV_STATE_DISABLED);
  UiAttitudeClick(PX4LITE_ATTITUDE_ACTION_MODE);
  assert(s_bias_calls == 4U);
}

/** @brief 覆盖电机详情的真实入口和一帧锁存，以及仿真设置、完成保留和清空。 */
static void TestMotorAttitudeTools(void)
{
  UiButton_t *hold;
  unsigned int i;
  assert(Display_LvglSetPage(DISPLAY_HMI_PAGE_MOTOR) == DISPLAY_OK);
  CompleteLayout();
  assert(Display_LvglSetPage(DISPLAY_HMI_PAGE_DETAILS) == DISPLAY_OK);
  memset(&s_framework_motor, 0, sizeof(s_framework_motor));
  s_framework_motor.header.valid = 1U;
  s_framework_motor.header.sequence = 42U;
  s_framework_motor.header.sample_time_ms = s_last_tick_ms;
  s_framework_motor.control_mode = 1U;
  s_framework_motor.attitude.valid = 1U;
  s_framework_motor.attitude.assist_applied = 1U;
  s_framework_motor.attitude.angle_cdeg[0] = 250;
  s_framework_motor.pulse_us[0] = 1408U;
  CompleteLayout();
  AssertLabelContains(s_row_labels[5], "Roll +2.50");
  AssertLabelContains(s_row_labels[1], "PWM 1408us");
  assert(RadioButton(UI_ACTION_ESTOP, 0U) != NULL);
  assert(RadioButton(UI_ACTION_PAGE, DISPLAY_HMI_PAGE_ATTITUDE_SIM) != NULL);
  hold = RadioButton(UI_ACTION_MOTOR_HOLD, 0U);
  UiMotorHoldClick(hold);
  s_framework_motor.attitude.angle_cdeg[0] = -400;
  s_framework_motor.pulse_us[0] = 1388U;
  Display_LvglUpdateDetails();
  AssertLabelContains(s_row_labels[0], "HELD #42");
  AssertLabelContains(s_row_labels[5], "Roll +2.50");
  AssertLabelContains(s_row_labels[1], "PWM 1408us");
  UiMotorHoldClick(hold);
  Display_LvglUpdateDetails();
  AssertLabelContains(s_row_labels[5], "Roll -4.00");
  AssertLabelContains(s_row_labels[1], "PWM 1388us");

  assert(Display_LvglSetPage(DISPLAY_HMI_PAGE_ATTITUDE_SIM) == DISPLAY_OK);
  CompleteLayout();
  AssertLabelContains(RadioButton(UI_ACTION_ATTITUDE_SIM, UI_SIM_CONTROLLER)->label, "Control PD");
  UiAttitudeSimClick(RadioButton(UI_ACTION_ATTITUDE_SIM, UI_SIM_DISTURBANCE));
  UiAttitudeSimClick(RadioButton(UI_ACTION_ATTITUDE_SIM, UI_SIM_START));
  Display_LvglUpdateAttitudeSim();
  AssertLabelContains(s_page_info, "Running");
  assert(RadioButton(UI_ACTION_ATTITUDE_SIM, UI_SIM_LIMIT)->obj->state & LV_STATE_DISABLED);
  for (i = 0U; i < 400U; i++) { App_StepAttitudeSim(); }
  Display_LvglUpdateAttitudeSim();
  AssertLabelContains(s_page_info, "Done");
  AssertLabelContains(s_row_labels[0], "PD / Pulse / limit 30%");
  UiAttitudeSimClick(RadioButton(UI_ACTION_ATTITUDE_SIM, UI_SIM_LIMIT));
  Display_LvglUpdateAttitudeSim();
  AssertLabelContains(RadioButton(UI_ACTION_ATTITUDE_SIM, UI_SIM_LIMIT)->label, "Limit 60%");
  AssertLabelContains(s_row_labels[0], "limit 30%");
  UiAttitudeSimClick(RadioButton(UI_ACTION_ATTITUDE_SIM, UI_SIM_RESET));
  Display_LvglUpdateAttitudeSim();
  AssertLabelContains(s_row_labels[0], "Choose settings");
}

/** @brief 校准轨道局部更新只提交两个滑块和一条进度变化带。 */
static unsigned EscDamagePixels(unsigned first)
{
  unsigned i, pixels = 0U, thumbs = 0U, tracks = 0U;
  assert(s_esc_dirty_count == first + 3U);
  for (i = first; i < s_esc_dirty_count; i++) {
    const lv_area_t *a = &s_esc_dirty[i];
    unsigned height = (unsigned)(a->y2 - a->y1 + 1);
    unsigned width = (unsigned)(a->x2 - a->x1 + 1);
    if (height == 26U) {
      assert(a->y1 == s_esc_cal_track->coords.y1 + 4 && width <= 17U);
      thumbs++;
    } else {
      assert(height == 5U && a->y1 == s_esc_cal_track->coords.y1 + 33);
      tracks++;
    }
    pixels += width * height;
  }
  assert(thumbs == 2U && tracks == 1U);
  return pixels;
}

/** @brief 验证电机入口、断电时的校准控件与离页取消，不调用真实 PWM。 */
static void TestEscCalibrationPage(void)
{
  UiButton_t *high;
  unsigned first;
  assert(Display_LvglSetPage(DISPLAY_HMI_PAGE_MOTOR) == DISPLAY_OK);
  CompleteLayout();
  AssertLabelContains(RadioButton(UI_ACTION_PAGE, DISPLAY_HMI_PAGE_ESC_CAL)->label, "ESC Cal >");
  s_esc_mock.min_us = 1000U;
  s_esc_mock.max_us = 2000U;
  s_esc_mock.power_off = 1U;
  assert(Display_LvglSetPage(DISPLAY_HMI_PAGE_ESC_CAL) == DISPLAY_OK);
  CompleteLayout();
  assert(HasVisibleLabel("ESC Cal"));
  AssertLabelContains(s_page_info, "Off confirmed");
  s_esc_mock.power_pending = 1U;
  Display_LvglUpdateEscCalibration();
  AssertLabelContains(s_page_info, "Off confirmed");
  s_esc_mock.power_pending = 0U;
  high = RadioButton(UI_ACTION_ESC_CAL, PX4LITE_ESC_HIGH);
  assert(high->obj->state & LV_STATE_DISABLED);
  assert(!(s_esc_cal_track->state & LV_STATE_DISABLED));
  assert(s_motor_pwm_bars[0]->flags & LV_OBJ_FLAG_HIDDEN);
  assert(s_esc_cal_track->coords.x2-s_esc_cal_track->coords.x1+1 == 650);
  assert(s_esc_cal_preview_label->coords.x1 > s_esc_cal_track->coords.x2);
  assert(s_esc_cal_preview_label->coords.y1 >= s_esc_cal_track->coords.y1 &&
         s_esc_cal_preview_label->coords.y2 <= s_esc_cal_track->coords.y2);
  UiEscCalAction(PX4LITE_ESC_HIGH);
  assert(!s_esc_calls);
  s_content_pending = 0U;
  UiEscCalTouch(LV_EVENT_PRESSED, 18U);
  UiEscCalTouch(LV_EVENT_PRESSING, 100U);
  assert(!s_esc_dirty_count && s_esc_redraw_height == 42U);
  s_esc_frame_pending = 1U;
  UiEscCalPreview(s_esc_cal_frame_due_ms);
  assert(!s_esc_dirty_count && s_esc_cal_draw_percent == 0U);
  s_esc_frame_pending = 0U;
  UiEscCalPreview(s_esc_cal_frame_due_ms);
  assert(EscDamagePixels(0U) <= 4300U);
  UiEscCalAction(PX4LITE_ESC_HIGH);
  assert(!s_esc_calls && !s_content_pending && s_esc_cal_percent == 100U);
  AssertLabelContains(s_esc_cal_preview_label, "Select 100%");
  UiEscCalTouch(LV_EVENT_RELEASED, 100U);
  assert(s_content_pending && !s_esc_calls);
  Display_LvglUpdateEscCalibration();
  assert(!(high->obj->state & LV_STATE_DISABLED));
  UiEscCalAction(PX4LITE_ESC_HIGH);
  Display_LvglUpdateEscCalibration();
  AssertLabelContains(s_page_info, "Checking battery off");
  s_esc_mock.phase = PX4LITE_ESC_CAL_HIGH;
  s_esc_mock.output_us = 2000U;
  s_esc_mock.remaining_high_s = 30U;
  Display_LvglUpdateEscCalibration();
  AssertLabelContains(s_row_labels[1], "2000 us");
  AssertLabelContains(s_row_labels[3], "Time to connect: 30 s");
  s_esc_mock.power_seen = 1U;
  s_esc_mock.power_off = 0U;
  s_esc_mock.remaining_high_s = 10U;
  Display_LvglUpdateEscCalibration();
  AssertLabelContains(s_row_labels[3], "High PWM time left: 10 s");
  assert(!(RadioButton(UI_ACTION_ESC_CAL, PX4LITE_ESC_LOW)->obj->state & LV_STATE_DISABLED));
  UiEscCalTouch(LV_EVENT_PRESSED, 100U);
  first = s_esc_dirty_count;
  UiEscCalTouch(LV_EVENT_PRESSING, 99U);
  UiEscCalPreview(s_esc_cal_frame_due_ms);
  assert(EscDamagePixels(first) < 1000U && s_esc_calls == 1U);
  UiEscCalTouch(LV_EVENT_PRESSING, 100U);
  UiEscCalPreview(s_esc_cal_frame_due_ms);
  first = s_esc_dirty_count;
  UiEscCalTouch(LV_EVENT_PRESSING, 0U);
  UiEscCalPreview(s_esc_cal_frame_due_ms);
  assert(EscDamagePixels(first) <= 4300U);
  assert(s_esc_calls == 1U);
  UiEscCalTouch(LV_EVENT_PRESS_LOST, 0U);
  assert(s_esc_calls == 1U && s_esc_cal_percent == 100U);
  UiEscCalTouch(LV_EVENT_PRESSED, 100U);
  UiEscCalTouch(LV_EVENT_RELEASED, 0U);
  assert(s_esc_calls == 2U);
  Display_LvglUpdateEscCalibration();
  AssertLabelContains(s_row_labels[1], "1000 us");
  assert(Display_LvglSetPage(DISPLAY_HMI_PAGE_MOTOR) == DISPLAY_OK);
  assert(s_esc_calls == 3U && s_esc_mock.phase == PX4LITE_ESC_CAL_ABORTED);
}

int main(void)
{
  TestRoutes();
  TestClosedPrimaryPages();
  TestModuleNavigationHighlight();
  TestSelectedLoraPeer();
  TestLoraControls();
  TestLoraPowerWarning();
  TestLoraConfigReadback();
  TestRadioExperiment();
  TestAlarmsWithoutSummary();
  TestPeriodicReadoutCoalescing();
  TestDetailsModule();
  TestClosedModuleShortcuts();
  TestBaroAndRemoteIdReadings();
  TestGnssReadings();
  TestImuReadings();
  TestLocalPageSelection();
  TestImuTools();
  TestImuRecords();
  TestBiasMode();
  TestMotorAttitudeTools();
  TestEscCalibrationPage();
  puts("module pages: five routes, reopen, navigation, readings, alarms, LoRa Lab settings, verification, isolation and controls PASS");
  return 0;
}
