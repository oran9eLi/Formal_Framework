/**
 * @file lora_tx_power.h
 * @brief LoRa 无线发送功率上限，供驱动、发送会话和界面共用，不依赖外设。
 */
#ifndef LORA_TX_POWER_H
#define LORA_TX_POWER_H

#include <stdint.h>

#define LORA_TX_MAX_DBM 21U /**< 允许的最大发射功率，单位 dBm，包含边界值。 */

/** @brief E22-400T30D 的四个读回档位均非零。缺失、未解码或超限时禁止发射。 */
static inline uint8_t Lora_TxPowerAllowed(uint8_t known, uint8_t dbm)
{
  return (uint8_t)(known && dbm != 0U && dbm <= LORA_TX_MAX_DBM);
}

#endif
