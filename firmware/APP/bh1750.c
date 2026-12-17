/**
  ******************************************************************************
  * @file    bh1750.c
  * @brief   Minimal BH1750FVI driver.
  *
  *  The BH1750 has no registers to read, only "opcodes" that are written:
  *    0x01  Power On
  *    0x20  One Time H-Resolution Mode: 1 lx resolution, 120 ms typ /
  *          180 ms max, then automatic Power Down (lowest power)
  *  The result is read as 2 bytes (high byte first): lux = count / 1.2
  ******************************************************************************
  */
#include "bh1750.h"

#define OP_POWER_ON          0x01U
#define OP_ONE_TIME_H_RES    0x20U
#define I2C_TIMEOUT_MS       20U

static HAL_StatusTypeDef send_op(I2C_HandleTypeDef *hi2c, uint8_t addr7, uint8_t op)
{
  return HAL_I2C_Master_Transmit(hi2c, (uint16_t)(addr7 << 1), &op, 1U, I2C_TIMEOUT_MS);
}

HAL_StatusTypeDef BH1750_StartOneTimeH(I2C_HandleTypeDef *hi2c, uint8_t addr7)
{
  if (send_op(hi2c, addr7, OP_POWER_ON) != HAL_OK)
  {
    return HAL_ERROR;
  }
  return send_op(hi2c, addr7, OP_ONE_TIME_H_RES);
}

HAL_StatusTypeDef BH1750_ReadLux(I2C_HandleTypeDef *hi2c, uint8_t addr7, uint32_t *lux_x10)
{
  uint8_t d[2];
  uint32_t count;

  if (HAL_I2C_Master_Receive(hi2c, (uint16_t)(addr7 << 1), d, 2U, I2C_TIMEOUT_MS) != HAL_OK)
  {
    return HAL_ERROR;
  }
  count = ((uint32_t)d[0] << 8) | (uint32_t)d[1];

  /* lux = count / 1.2  ->  lux*10 = count * 10 / 1.2 = count * 25 / 3 */
  *lux_x10 = (count * 25U + 1U) / 3U;
  return HAL_OK;
}
