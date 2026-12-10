/**
 * @file px4lite_lora_test.h
 * @brief 教学专项发送状态机的内部接口，只有CommTask可调用。
 */
#ifndef PX4LITE_LORA_TEST_H
#define PX4LITE_LORA_TEST_H
#include "px4lite_lora_lab.h"

/** @brief 初始化专项私有定时器及默认参数，不访问无线模块。 */
void Px4Lite_LoraTestInit(Px4Lite_LabTest_t *test);
/** 是否已回到当前型号经过读回的普通透明预设。 */
uint8_t Px4Lite_LoraLabNormalReady(const Px4Lite_LoRaConfig_t *radio);
/** @brief 消费本轮请求并检查已发布的配置事实，空指针代表本拍没有请求。 */
void Px4Lite_LoraTestStep(Px4Lite_LabSnapshot_t *state, const Px4Lite_LabRequest_t *request, uint32_t now_ms);
/** @brief 专项模式每拍最多提交一帧，不能调度普通广播。 */
Px4Lite_Result_t Px4Lite_LoraTestTx(Px4Lite_LabSnapshot_t *state, uint32_t now_ms);
#endif
