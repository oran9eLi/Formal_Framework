/**
 * @file lora_tx_power.h
 * @brief LoRa 无线发送功率上限，供驱动、发送会话和界面共用，不依赖外设。
 */
#ifndef LORA_TX_POWER_H
#define LORA_TX_POWER_H

#include <stdint.h>
#include "lora_t12s_profile.h"

#if LORA_RADIO_T12S
#define LORA_TX_MAX_DBM LORA_T12S_TX_DBM
#else
#define LORA_TX_MAX_DBM 21U /**< 允许的最大发射功率，单位 dBm，包含边界值。 */
#endif

/** @brief 本工程两种模块的离散功率表均无零档，缺失、未解码或超限时禁止发射。 */
static inline uint8_t Lora_TxPowerAllowed(uint8_t known, uint8_t dbm)
{
  return (uint8_t)(known && dbm != 0U && dbm <= LORA_TX_MAX_DBM);
}

#endif
