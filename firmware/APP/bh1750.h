/**
  ******************************************************************************
  * @file    bh1750.h
  * @brief   Minimal BH1750FVI ambient light sensor driver (I2C).
  *
  *  Hardware:
  *    - Shares I2C1 (PB8/PB9) and the switched rail VDD_SENS with the BME280
  *    - ADDR tied to GND -> 7-bit address 0x23
  *    - DVI driven by an RC delay from VDD_SENS (asynchronous reset after
  *      power-up, required by the datasheet)
  ******************************************************************************
  */
#ifndef BH1750_H
#define BH1750_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32l4xx_hal.h"
#include <stdint.h>

#define BH1750_I2C_ADDR_L        0x23U   /* 7-bit address, ADDR = GND        */
#define BH1750_MEAS_TIME_MAX_MS  180U    /* one-time H-resolution, maximum   */

/* Send "Power On" then "One Time H-Resolution Mode".
 * The result is ready after at most BH1750_MEAS_TIME_MAX_MS; then the
 * sensor powers itself down automatically. */
HAL_StatusTypeDef BH1750_StartOneTimeH(I2C_HandleTypeDef *hi2c, uint8_t addr7);

/* Read the 16-bit result and convert it: lux = count / 1.2.
 * Output unit: 0.1 lx (e.g. 4523 = 452.3 lx). */
HAL_StatusTypeDef BH1750_ReadLux(I2C_HandleTypeDef *hi2c, uint8_t addr7, uint32_t *lux_x10);

#ifdef __cplusplus
}
#endif

#endif /* BH1750_H */
