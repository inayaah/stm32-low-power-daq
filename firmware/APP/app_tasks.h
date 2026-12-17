/**
  ******************************************************************************
  * @file    app_tasks.h
  * @brief   Application layer: RTOS objects, tasks, ISR callbacks, low power.
  ******************************************************************************
  */
#ifndef APP_TASKS_H
#define APP_TASKS_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* ---- Application settings ----------------------------------------------- */
#define APP_DEFAULT_PERIOD_S     2U     /* sampling period after reset        */
#define APP_MIN_PERIOD_S         1U
#define APP_MAX_PERIOD_S         60U

#define APP_FILTER_LEN           4U     /* moving-average window (samples)    */
#define APP_TEMP_OFFSET_C100     0      /* calibration offset, 0.01 degC      */
#define APP_HUM_OFFSET_C100      0      /* calibration offset, 0.01 %RH       */

/* ---- Event group bits (xSysEvent) --------------------------------------- */
#define EVT_PARAM_UPDATED        (1UL << 0)   /* new period is in xParamQueue */
#define EVT_SAMPLE_NOW           (1UL << 1)   /* acquire immediately          */

/* ---- Message passed CollectTask -> ProcessTask (xDataQueue) -------------- */
typedef struct
{
  uint32_t tick_ms;        /* time of the measurement (RTOS ticks = ms)       */
  int32_t  temp_c100;      /* 0.01 degC                                       */
  uint32_t hum_q10;        /* 1/1024 %RH (raw BME280 format)                  */
  uint32_t press_pa;       /* Pa                                              */
  uint32_t light_x10;      /* 0.1 lx (BH1750)                                 */
  uint8_t  status;         /* bit0: BME280 error, bit1: BH1750 error          */
} SensorSample_t;

/* Create all queues, mutexes, the event group and the 4 tasks.
 * Call once from MX_FREERTOS_Init(), before the scheduler starts. */
void App_Init(void);

#ifdef __cplusplus
}
#endif

#endif /* APP_TASKS_H */
