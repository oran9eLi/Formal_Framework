/**
 * @file lora_t12s_profile.h
 * @brief E28-2G4T12S 多制式 V2.0 模块台架配置，供驱动和实验界面共用。
 * @details M2 由转接板上拉。2 Mbps 对应手册 SPED=7 的 FSK 档；
 * 空速和中心频率不提供占用带宽或核准范围的证明。
 */
#ifndef LORA_T12S_PROFILE_H
#define LORA_T12S_PROFILE_H

#include <stdint.h>

#ifndef LORA_RADIO_T12S
#define LORA_RADIO_T12S 1
#endif

#define LORA_T12S_DEFAULT_CHANNEL    2U
#define LORA_T12S_CLASSROOM_CHANNELS LORA_T12S_DEFAULT_CHANNEL, 5U, 8U, 11U
#define LORA_T12S_UART_BAUD          9600UL
#define LORA_T12S_AIR_BPS            2000000UL
#define LORA_T12S_TX_DBM             4U
#define LORA_T12S_MAX_PACKET         121U /**< 普通发送采用的保守串口帧上限，包含定点前缀。 */

/** @brief 模块可受理的串口发送长度，驱动排队和 BSP DMA 暂存共用。 */
#if LORA_RADIO_T12S
#define LORA_RADIO_TX_CAPACITY LORA_T12S_MAX_PACKET
#else
#define LORA_RADIO_TX_CAPACITY 280U
#endif

/** @brief 本版只允许四个经明确选定的 2 Mbps 测试信道。 */
static inline uint8_t Lora_T12sClassroomChannel(uint8_t channel)
{
  static const uint8_t channels[] = { LORA_T12S_CLASSROOM_CHANNELS };
  uint8_t i;
  for (i = 0U; i < sizeof(channels); ++i) {
    if (channel == channels[i]) { return 1U; }
  }
  return 0U;
}

#endif
