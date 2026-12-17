/**
  ******************************************************************************
  * @file    bme280.c
  * @brief   Minimal BME280 driver.
  *
  *  - Forced mode: the sensor makes ONE measurement and goes back to sleep.
  *    This is the lowest-power way to use it (Bosch "weather monitoring" mode).
  *  - Oversampling x1 for T, P, H, IIR filter off.
  *  - Compensation formulas: 32-bit integer versions from the Bosch datasheet.
  *  - Waiting uses vTaskDelay(), so the CPU can sleep while the sensor converts.
  *    This driver must therefore be called from a FreeRTOS task.
  ******************************************************************************
  */
#include "bme280.h"
#include "FreeRTOS.h"
#include "task.h"

/* ---- Register map ------------------------------------------------------- */
#define REG_CALIB_00      0x88U   /* 0x88..0xA1 : T1..P9, H1 (26 bytes) */
#define REG_CHIP_ID       0xD0U
#define REG_CALIB_26      0xE1U   /* 0xE1..0xE7 : H2..H6 (7 bytes)      */
#define REG_CTRL_HUM      0xF2U
#define REG_STATUS        0xF3U
#define REG_CTRL_MEAS     0xF4U
#define REG_CONFIG        0xF5U
#define REG_DATA          0xF7U   /* 0xF7..0xFE : P, T, H raw (8 bytes) */

#define STATUS_MEASURING  0x08U
#define STATUS_IM_UPDATE  0x01U

#define OSRS_X1           0x01U
#define MODE_FORCED       0x01U

#define I2C_TIMEOUT_MS    20U

/* ---- Low-level register access ------------------------------------------ */
static HAL_StatusTypeDef rd(BME280_Dev_t *dev, uint8_t reg, uint8_t *buf, uint16_t len)
{
  return HAL_I2C_Mem_Read(dev->hi2c, dev->addr8, reg, I2C_MEMADD_SIZE_8BIT,
                          buf, len, I2C_TIMEOUT_MS);
}

static HAL_StatusTypeDef wr(BME280_Dev_t *dev, uint8_t reg, uint8_t val)
{
  return HAL_I2C_Mem_Write(dev->hi2c, dev->addr8, reg, I2C_MEMADD_SIZE_8BIT,
                           &val, 1U, I2C_TIMEOUT_MS);
}

/* ---- Public functions ---------------------------------------------------- */
HAL_StatusTypeDef BME280_Init(BME280_Dev_t *dev, I2C_HandleTypeDef *hi2c, uint8_t addr7)
{
  uint8_t id = 0U;
  uint8_t st = 0U;
  uint8_t c[26];
  uint8_t h[7];
  uint32_t tries;

  dev->hi2c  = hi2c;
  dev->addr8 = (uint16_t)(addr7 << 1);
  dev->t_fine = 0;

  if (rd(dev, REG_CHIP_ID, &id, 1U) != HAL_OK) { return HAL_ERROR; }
  if (id != BME280_CHIP_ID)                     { return HAL_ERROR; }

  /* After power-up the chip copies its NVM into registers; wait until done */
  for (tries = 0U; tries < 10U; tries++)
  {
    if (rd(dev, REG_STATUS, &st, 1U) != HAL_OK) { return HAL_ERROR; }
    if ((st & STATUS_IM_UPDATE) == 0U) { break; }
    vTaskDelay(pdMS_TO_TICKS(1));
  }

  if (rd(dev, REG_CALIB_00, c, 26U) != HAL_OK) { return HAL_ERROR; }
  if (rd(dev, REG_CALIB_26, h, 7U)  != HAL_OK) { return HAL_ERROR; }

  /* All values are little-endian */
  dev->calib.dig_T1 = (uint16_t)(c[1]  << 8 | c[0]);
  dev->calib.dig_T2 = (int16_t) (c[3]  << 8 | c[2]);
  dev->calib.dig_T3 = (int16_t) (c[5]  << 8 | c[4]);
  dev->calib.dig_P1 = (uint16_t)(c[7]  << 8 | c[6]);
  dev->calib.dig_P2 = (int16_t) (c[9]  << 8 | c[8]);
  dev->calib.dig_P3 = (int16_t) (c[11] << 8 | c[10]);
  dev->calib.dig_P4 = (int16_t) (c[13] << 8 | c[12]);
  dev->calib.dig_P5 = (int16_t) (c[15] << 8 | c[14]);
  dev->calib.dig_P6 = (int16_t) (c[17] << 8 | c[16]);
  dev->calib.dig_P7 = (int16_t) (c[19] << 8 | c[18]);
  dev->calib.dig_P8 = (int16_t) (c[21] << 8 | c[20]);
  dev->calib.dig_P9 = (int16_t) (c[23] << 8 | c[22]);
  /* c[24] (0xA0) is reserved */
  dev->calib.dig_H1 = c[25];

  dev->calib.dig_H2 = (int16_t)(h[1] << 8 | h[0]);
  dev->calib.dig_H3 = h[2];
  /* H4 and H5 are 12-bit values packed into 3 bytes (0xE4, 0xE5, 0xE6) */
  dev->calib.dig_H4 = (int16_t)(((int16_t)(int8_t)h[3] * 16) | (int16_t)(h[4] & 0x0FU));
  dev->calib.dig_H5 = (int16_t)(((int16_t)(int8_t)h[5] * 16) | (int16_t)(h[4] >> 4));
  dev->calib.dig_H6 = (int8_t)h[6];

  return HAL_OK;
}

/* Temperature in 0.01 degC. Also sets t_fine used by P and H. */
static int32_t comp_T(BME280_Dev_t *dev, int32_t adc_T)
{
  const BME280_Calib_t *k = &dev->calib;
  int32_t var1, var2;

  var1 = ((((adc_T >> 3) - ((int32_t)k->dig_T1 << 1))) * ((int32_t)k->dig_T2)) >> 11;
  var2 = (((((adc_T >> 4) - ((int32_t)k->dig_T1)) *
            ((adc_T >> 4) - ((int32_t)k->dig_T1))) >> 12) *
          ((int32_t)k->dig_T3)) >> 14;
  dev->t_fine = var1 + var2;
  return (dev->t_fine * 5 + 128) >> 8;
}

/* Pressure in Pa (32-bit integer version) */
static uint32_t comp_P(BME280_Dev_t *dev, int32_t adc_P)
{
  const BME280_Calib_t *k = &dev->calib;
  int32_t var1, var2;
  uint32_t p;

  var1 = (((int32_t)dev->t_fine) >> 1) - (int32_t)64000;
  var2 = (((var1 >> 2) * (var1 >> 2)) >> 11) * ((int32_t)k->dig_P6);
  var2 = var2 + ((var1 * ((int32_t)k->dig_P5)) << 1);
  var2 = (var2 >> 2) + (((int32_t)k->dig_P4) << 16);
  var1 = (((k->dig_P3 * (((var1 >> 2) * (var1 >> 2)) >> 13)) >> 3) +
          ((((int32_t)k->dig_P2) * var1) >> 1)) >> 18;
  var1 = ((((32768 + var1)) * ((int32_t)k->dig_P1)) >> 15);
  if (var1 == 0)
  {
    return 0U; /* avoid division by zero */
  }
  p = (((uint32_t)(((int32_t)1048576) - adc_P) - (uint32_t)(var2 >> 12))) * 3125U;
  if (p < 0x80000000U)
  {
    p = (p << 1) / ((uint32_t)var1);
  }
  else
  {
    p = (p / (uint32_t)var1) * 2U;
  }
  var1 = (((int32_t)k->dig_P9) * ((int32_t)(((p >> 3) * (p >> 3)) >> 13))) >> 12;
  var2 = (((int32_t)(p >> 2)) * ((int32_t)k->dig_P8)) >> 13;
  p = (uint32_t)((int32_t)p + ((var1 + var2 + k->dig_P7) >> 4));
  return p;
}

/* Humidity in 1/1024 %RH */
static uint32_t comp_H(BME280_Dev_t *dev, int32_t adc_H)
{
  const BME280_Calib_t *k = &dev->calib;
  int32_t v;

  v = (dev->t_fine - ((int32_t)76800));
  v = (((((adc_H << 14) - (((int32_t)k->dig_H4) << 20) - (((int32_t)k->dig_H5) * v)) +
         ((int32_t)16384)) >> 15) *
       (((((((v * ((int32_t)k->dig_H6)) >> 10) *
            (((v * ((int32_t)k->dig_H3)) >> 11) + ((int32_t)32768))) >> 10) +
          ((int32_t)2097152)) * ((int32_t)k->dig_H2) + 8192) >> 14));
  v = (v - (((((v >> 15) * (v >> 15)) >> 7) * ((int32_t)k->dig_H1)) >> 4));
  v = (v < 0) ? 0 : v;
  v = (v > 419430400) ? 419430400 : v;
  return (uint32_t)(v >> 12);
}

HAL_StatusTypeDef BME280_ReadForced(BME280_Dev_t *dev, BME280_Data_t *out)
{
  uint8_t d[8];
  uint8_t st = 0U;
  uint32_t tries;
  int32_t adc_P, adc_T, adc_H;

  /* ctrl_hum must be written BEFORE ctrl_meas to take effect */
  if (wr(dev, REG_CTRL_HUM, OSRS_X1) != HAL_OK) { return HAL_ERROR; }
  if (wr(dev, REG_CONFIG, 0x00U) != HAL_OK)     { return HAL_ERROR; } /* filter off */
  /* osrs_t = x1, osrs_p = x1, mode = forced -> starts one conversion */
  if (wr(dev, REG_CTRL_MEAS, (uint8_t)((OSRS_X1 << 5) | (OSRS_X1 << 2) | MODE_FORCED)) != HAL_OK)
  {
    return HAL_ERROR;
  }

  /* Max conversion time with x1 oversampling is about 9.3 ms */
  vTaskDelay(pdMS_TO_TICKS(10));
  for (tries = 0U; tries < 10U; tries++)
  {
    if (rd(dev, REG_STATUS, &st, 1U) != HAL_OK) { return HAL_ERROR; }
    if ((st & STATUS_MEASURING) == 0U) { break; }
    vTaskDelay(pdMS_TO_TICKS(2));
  }
  if ((st & STATUS_MEASURING) != 0U) { return HAL_TIMEOUT; }

  /* Burst read P, T, H in one transaction so they belong together */
  if (rd(dev, REG_DATA, d, 8U) != HAL_OK) { return HAL_ERROR; }

  adc_P = (int32_t)(((uint32_t)d[0] << 12) | ((uint32_t)d[1] << 4) | ((uint32_t)d[2] >> 4));
  adc_T = (int32_t)(((uint32_t)d[3] << 12) | ((uint32_t)d[4] << 4) | ((uint32_t)d[5] >> 4));
  adc_H = (int32_t)(((uint32_t)d[6] << 8)  |  (uint32_t)d[7]);

  out->temperature = comp_T(dev, adc_T);   /* must be first: sets t_fine */
  out->pressure    = comp_P(dev, adc_P);
  out->humidity    = comp_H(dev, adc_H);
  return HAL_OK;
}
