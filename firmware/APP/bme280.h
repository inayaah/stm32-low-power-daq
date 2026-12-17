/**
  ******************************************************************************
  * @file    bme280.h
  * @brief   Minimal BME280 driver (I2C, forced mode, integer compensation).
  *
  *  Hardware (see schematic):
  *    - I2C1 on PB8 (SCL) / PB9 (SDA), 4.7k pull-ups to VDD_SENS
  *    - CSB tied to VDD_SENS  -> I2C mode
  *    - SDO tied to GND       -> 7-bit address 0x76
  ******************************************************************************
  */
#ifndef BME280_H
#define BME280_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32l4xx_hal.h"
#include <stdint.h>

#define BME280_I2C_ADDR_SDO_LOW   0x76U   /* 7-bit address, SDO = GND */
#define BME280_CHIP_ID            0x60U

/* Calibration (trimming) values stored in the sensor's NVM */
typedef struct
{
  uint16_t dig_T1;
  int16_t  dig_T2;
  int16_t  dig_T3;
  uint16_t dig_P1;
  int16_t  dig_P2;
  int16_t  dig_P3;
  int16_t  dig_P4;
  int16_t  dig_P5;
  int16_t  dig_P6;
  int16_t  dig_P7;
  int16_t  dig_P8;
  int16_t  dig_P9;
  uint8_t  dig_H1;
  int16_t  dig_H2;
  uint8_t  dig_H3;
  int16_t  dig_H4;
  int16_t  dig_H5;
  int8_t   dig_H6;
} BME280_Calib_t;

/* One sensor instance */
typedef struct
{
  I2C_HandleTypeDef *hi2c;
  uint16_t           addr8;     /* HAL wants the 8-bit (shifted) address */
  BME280_Calib_t     calib;
  int32_t            t_fine;    /* shared between T, P and H compensation */
} BME280_Dev_t;

/* One compensated measurement */
typedef struct
{
  int32_t  temperature;   /* unit: 0.01 degC   (2534 = 25.34 degC)  */
  uint32_t pressure;      /* unit: Pa          (101325 = 1013.25 hPa) */
  uint32_t humidity;      /* unit: 1/1024 %RH  (47445 = 46.333 %RH)  */
} BME280_Data_t;

/* Check chip ID and read calibration data. Call after every power-up. */
HAL_StatusTypeDef BME280_Init(BME280_Dev_t *dev, I2C_HandleTypeDef *hi2c, uint8_t addr7);

/* Start one forced-mode conversion, wait for it, read and compensate. */
HAL_StatusTypeDef BME280_ReadForced(BME280_Dev_t *dev, BME280_Data_t *out);

#ifdef __cplusplus
}
#endif

#endif /* BME280_H */
