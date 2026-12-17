/**
  ******************************************************************************
  * @file    app_tasks.c
  * @brief   Low-power multi-sensor data acquisition terminal - application.
  *
  *  Task             Prio  Trigger          Job
  *  ---------------  ----  ---------------  -------------------------------------
  *  CommTask         4     queue set        UART RX parsing + sends data frames
  *  CmdTask          3     xCmdQueue        executes host commands, sends ACKs
  *  CollectTask      2     period / event   powers sensors, reads BME280 + BH1750, powers off
  *  ProcessTask      2     xDataQueue       filter + calibration + framing
  *  IDLE             0     automatic        tickless idle -> CPU sleeps (WFI)
  *
  *  RTOS objects (tasks share NO global variables, only these objects):
  *    xDataQueue   CollectTask -> ProcessTask   SensorSample_t
  *    xTxQueue     ProcessTask -> CommTask      TxFrame_t (ready-to-send frame)
  *    xCmdQueue    CommTask    -> CmdTask       CmdMsg_t (decoded command)
  *    xRxQueue     UART ISR    -> CommTask      received bytes (data)
 *    xRxSem       UART ISR    -> CommTask      binary semaphore: "bytes ready"
  *    xParamQueue  CmdTask     -> CollectTask   new period (mailbox, length 1)
  *    xI2CMutex    protects the I2C bus + sensor power switch
  *    xTxMutex     protects UART transmission (CommTask and CmdTask both send)
  *    xSysEvent    event group: EVT_PARAM_UPDATED, EVT_SAMPLE_NOW
 *    xCommSet     queue set {xRxSem, xTxQueue}: CommTask waits on both
  ******************************************************************************
  */
#include "app_tasks.h"
#include "protocol.h"
#include "bme280.h"
#include "bh1750.h"

#include "main.h"
#include "i2c.h"
#include "usart.h"

#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"
#include "event_groups.h"

/* ---- Task configuration ------------------------------------------------- */
#define PRIO_COMM        (tskIDLE_PRIORITY + 4)
#define PRIO_CMD         (tskIDLE_PRIORITY + 3)
#define PRIO_COLLECT     (tskIDLE_PRIORITY + 2)
#define PRIO_PROCESS     (tskIDLE_PRIORITY + 2)

#define STACK_COMM       256U   /* words (x4 = bytes) */
#define STACK_CMD        192U
#define STACK_COLLECT    256U
#define STACK_PROCESS    256U

#define LEN_DATA_Q       4U
#define LEN_TX_Q         4U
#define LEN_CMD_Q        4U
#define LEN_RX_Q         32U

#define RX_FRAME_TIMEOUT_MS   100U   /* drop a half-received frame after this */
#define UART_TX_TIMEOUT_MS    50U

/* ---- RTOS objects (private to this file) -------------------------------- */
static QueueHandle_t      xDataQueue;
static QueueHandle_t      xTxQueue;
static QueueHandle_t      xCmdQueue;
static QueueHandle_t      xRxQueue;
static QueueHandle_t      xParamQueue;
static QueueSetHandle_t   xCommSet;
static SemaphoreHandle_t  xRxSem;
static SemaphoreHandle_t  xI2CMutex;
static SemaphoreHandle_t  xTxMutex;
static EventGroupHandle_t xSysEvent;

/* One-byte buffer used by the UART receive interrupt (driver level only) */
static uint8_t s_rxByte;

/* ---- Task prototypes ----------------------------------------------------- */
static void CommTask(void *arg);
static void CmdTask(void *arg);
static void CollectTask(void *arg);
static void ProcessTask(void *arg);

/* ========================================================================= */
/*  Helpers                                                                  */
/* ========================================================================= */

/* Send bytes on USART2. The mutex makes sure two tasks never mix frames. */
static void Uart_Send(const uint8_t *buf, uint16_t len)
{
  if (xSemaphoreTake(xTxMutex, portMAX_DELAY) == pdTRUE)
  {
    (void)HAL_UART_Transmit(&huart2, (uint8_t *)buf, len, UART_TX_TIMEOUT_MS);
    (void)xSemaphoreGive(xTxMutex);
  }
}

static void Send_Ack(uint8_t cmd, uint8_t result, uint8_t value)
{
  uint8_t pl[3];
  TxFrame_t f;

  pl[0] = cmd;
  pl[1] = result;
  pl[2] = value;
  if (Proto_BuildFrame(FRAME_ACK, pl, 3U, &f) > 0U)
  {
    Uart_Send(f.buf, f.len);
  }
}

static void Uart_StartRx(void)
{
  (void)HAL_UART_Receive_IT(&huart2, &s_rxByte, 1U);
}

/* Sensor power switch: P-MOSFET high-side switch, gate pulled up.
 * PB0 LOW  -> MOSFET ON  -> sensor powered
 * PB0 HIGH -> MOSFET OFF -> sensor unpowered                               */
static void Sensor_PowerOn(void)
{
  HAL_GPIO_WritePin(SENSOR_PWR_EN_GPIO_Port, SENSOR_PWR_EN_Pin, GPIO_PIN_RESET);
}

static void Sensor_PowerOff(void)
{
  HAL_GPIO_WritePin(SENSOR_PWR_EN_GPIO_Port, SENSOR_PWR_EN_Pin, GPIO_PIN_SET);
}

static void Put_U16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void Put_U32(uint8_t *p, uint32_t v)
{
  p[0] = (uint8_t)v;         p[1] = (uint8_t)(v >> 8);
  p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);
}

/* ========================================================================= */
/*  Initialisation                                                           */
/* ========================================================================= */
void App_Init(void)
{
  uint32_t period_ms = APP_DEFAULT_PERIOD_S * 1000U;
  BaseType_t ok;

  xDataQueue  = xQueueCreate(LEN_DATA_Q, sizeof(SensorSample_t));
  xTxQueue    = xQueueCreate(LEN_TX_Q,   sizeof(TxFrame_t));
  xCmdQueue   = xQueueCreate(LEN_CMD_Q,  sizeof(CmdMsg_t));
  xRxQueue    = xQueueCreate(LEN_RX_Q,   sizeof(uint8_t));
  xParamQueue = xQueueCreate(1U,         sizeof(uint32_t));

  xRxSem      = xSemaphoreCreateBinary();   /* ISR -> CommTask signal */
  xI2CMutex   = xSemaphoreCreateMutex();
  xTxMutex    = xSemaphoreCreateMutex();
  xSysEvent   = xEventGroupCreate();

  /* CommTask waits on TWO sources at once: the "bytes received" semaphore
   * (given by the UART ISR) and the queue of frames to send. Both are put in
   * a queue set; its length = binary semaphore (1) + xTxQueue length. */
  xCommSet = xQueueCreateSet(1U + LEN_TX_Q);

  configASSERT(xDataQueue && xTxQueue && xCmdQueue && xRxQueue && xParamQueue);
  configASSERT(xRxSem && xI2CMutex && xTxMutex && xSysEvent && xCommSet);

  /* Members must be empty when added to the set */
  ok = xQueueAddToSet(xRxSem, xCommSet);    configASSERT(ok == pdPASS);
  ok = xQueueAddToSet(xTxQueue, xCommSet);  configASSERT(ok == pdPASS);

  /* Give CollectTask its start-up period through the mailbox */
  (void)xQueueOverwrite(xParamQueue, &period_ms);

  vQueueAddToRegistry(xDataQueue, "xDataQueue");
  vQueueAddToRegistry(xTxQueue,   "xTxQueue");
  vQueueAddToRegistry(xCmdQueue,  "xCmdQueue");
  vQueueAddToRegistry(xRxSem,     "xRxSem");
  vQueueAddToRegistry(xI2CMutex,  "xI2CMutex");
  vQueueAddToRegistry(xTxMutex,   "xTxMutex");

  /* Stop here (configASSERT) if the heap is too small for a task */
  ok = xTaskCreate(CommTask,    "Comm",    STACK_COMM,    NULL, PRIO_COMM,    NULL);
  configASSERT(ok == pdPASS);
  ok = xTaskCreate(CmdTask,     "Cmd",     STACK_CMD,     NULL, PRIO_CMD,     NULL);
  configASSERT(ok == pdPASS);
  ok = xTaskCreate(CollectTask, "Collect", STACK_COLLECT, NULL, PRIO_COLLECT, NULL);
  configASSERT(ok == pdPASS);
  ok = xTaskCreate(ProcessTask, "Process", STACK_PROCESS, NULL, PRIO_PROCESS, NULL);
  configASSERT(ok == pdPASS);
  (void)ok;
}

/* ========================================================================= */
/*  CommTask - UART receive parsing and data frame upload                    */
/* ========================================================================= */
static void CommTask(void *arg)
{
  ProtoParser_t parser;
  CmdMsg_t cmd;
  TxFrame_t frame;
  uint8_t byte;
  QueueSetMemberHandle_t who;
  TickType_t wait;
  int r;

  (void)arg;
  Proto_ParserReset(&parser);
  Uart_StartRx();

  for (;;)
  {
    /* Normally sleep forever until something happens.
     * If a frame is half-received, only wait RX_FRAME_TIMEOUT_MS for the rest. */
    wait = Proto_ParserBusy(&parser) ? pdMS_TO_TICKS(RX_FRAME_TIMEOUT_MS) : portMAX_DELAY;
    who = xQueueSelectFromSet(xCommSet, wait);

    if (who == NULL)
    {
      Proto_ParserReset(&parser);              /* inter-byte timeout */
    }
    else if (who == (QueueSetMemberHandle_t)xRxSem)
    {
      /* The ISR signalled "bytes ready": take the semaphore, then process
       * every byte that is waiting in xRxQueue. */
      (void)xSemaphoreTake(xRxSem, 0);
      while (xQueueReceive(xRxQueue, &byte, 0) == pdPASS)
      {
        r = Proto_ParseByte(&parser, byte, &cmd);
        if (r == PROTO_FRAME_OK)
        {
          if (xQueueSend(xCmdQueue, &cmd, 0) != pdPASS)
          {
            Send_Ack(cmd.cmd, ACK_BUSY, 0U);
          }
        }
        else if (r == PROTO_FRAME_CRC_ERR)
        {
          Send_Ack(0xFFU, ACK_CRC_ERROR, 0U);
        }
        else
        {
          /* frame not finished yet */
        }
      }
    }
    else if (who == (QueueSetMemberHandle_t)xTxQueue)
    {
      if (xQueueReceive(xTxQueue, &frame, 0) == pdPASS)
      {
        Uart_Send(frame.buf, frame.len);
      }
    }
    else
    {
      /* not possible */
    }
  }
}

/* ========================================================================= */
/*  CmdTask - executes host commands                                         */
/* ========================================================================= */
static void CmdTask(void *arg)
{
  CmdMsg_t cmd;
  uint8_t period_s = (uint8_t)APP_DEFAULT_PERIOD_S;
  uint32_t period_ms;

  (void)arg;

  for (;;)
  {
    if (xQueueReceive(xCmdQueue, &cmd, portMAX_DELAY) != pdPASS)
    {
      continue;
    }

    switch (cmd.cmd)
    {
      case CMD_SET_PERIOD:
        if ((cmd.len == 1U) &&
            (cmd.payload[0] >= APP_MIN_PERIOD_S) &&
            (cmd.payload[0] <= APP_MAX_PERIOD_S))
        {
          period_s  = cmd.payload[0];
          period_ms = (uint32_t)period_s * 1000U;
          (void)xQueueOverwrite(xParamQueue, &period_ms);      /* new value  */
          (void)xEventGroupSetBits(xSysEvent, EVT_PARAM_UPDATED); /* tell it */
          Send_Ack(cmd.cmd, ACK_OK, period_s);
        }
        else
        {
          Send_Ack(cmd.cmd, ACK_BAD_PARAM, period_s);
        }
        break;

      case CMD_GET_PERIOD:
        Send_Ack(cmd.cmd, ACK_OK, period_s);
        break;

      case CMD_SAMPLE_NOW:
        (void)xEventGroupSetBits(xSysEvent, EVT_SAMPLE_NOW);
        Send_Ack(cmd.cmd, ACK_OK, 0U);
        break;

      default:
        Send_Ack(cmd.cmd, ACK_UNKNOWN_CMD, 0U);
        break;
    }
  }
}

/* ========================================================================= */
/*  CollectTask - periodic acquisition with sensor power gating              */
/* ========================================================================= */
static uint8_t Acquire(BME280_Dev_t *dev, SensorSample_t *s)
{
  BME280_Data_t d;
  uint8_t bme_ok = 0U;
  uint8_t light_ok = 0U;
  uint8_t light_started = 0U;
  TickType_t t_light = 0U;
  TickType_t elapsed;

  s->tick_ms   = (uint32_t)xTaskGetTickCount();
  s->temp_c100 = 0;
  s->hum_q10   = 0U;
  s->press_pa  = 0U;
  s->light_x10 = 0U;

  if (xSemaphoreTake(xI2CMutex, pdMS_TO_TICKS(100)) == pdTRUE)
  {
    Sensor_PowerOn();
    /* BME280 start-up 2 ms; BH1750 DVI reset released by RC (tau = 1 ms) */
    vTaskDelay(pdMS_TO_TICKS(5));

    if (HAL_I2C_Init(&hi2c1) == HAL_OK)
    {
      /* 1) Start the slow light measurement first (up to 180 ms) ... */
      if (BH1750_StartOneTimeH(&hi2c1, BH1750_I2C_ADDR_L) == HAL_OK)
      {
        light_started = 1U;
        t_light = xTaskGetTickCount();
      }

      /* 2) ... and read the BME280 while the BH1750 is converting */
      if ((BME280_Init(dev, &hi2c1, BME280_I2C_ADDR_SDO_LOW) == HAL_OK) &&
          (BME280_ReadForced(dev, &d) == HAL_OK))
      {
        s->temp_c100 = d.temperature;
        s->hum_q10   = d.humidity;
        s->press_pa  = d.pressure;
        bme_ok = 1U;
      }

      /* 3) Sleep for the rest of the light conversion time, then read it */
      if (light_started)
      {
        elapsed = xTaskGetTickCount() - t_light;
        if (elapsed < pdMS_TO_TICKS(BH1750_MEAS_TIME_MAX_MS))
        {
          vTaskDelay(pdMS_TO_TICKS(BH1750_MEAS_TIME_MAX_MS) - elapsed);
        }
        if (BH1750_ReadLux(&hi2c1, BH1750_I2C_ADDR_L, &s->light_x10) == HAL_OK)
        {
          light_ok = 1U;
        }
      }
    }

    /* Release the pins (analog mode) BEFORE removing power, so nothing
     * back-powers the sensors and the I2C peripheral does not see a fake START */
    (void)HAL_I2C_DeInit(&hi2c1);
    Sensor_PowerOff();
    (void)xSemaphoreGive(xI2CMutex);
  }

  s->status = (uint8_t)((bme_ok ? 0U : DATA_STATUS_SENSOR_ERR) |
                        (light_ok ? 0U : DATA_STATUS_LIGHT_ERR));
  return (uint8_t)(bme_ok && light_ok);
}

static void CollectTask(void *arg)
{
  BME280_Dev_t dev;
  SensorSample_t sample;
  uint32_t period_ms = APP_DEFAULT_PERIOD_S * 1000U;
  TickType_t next, now, wait;
  EventBits_t ev;

  (void)arg;

  /* Take the start-up period from the mailbox */
  (void)xQueueReceive(xParamQueue, &period_ms, 0);

  /* Sensor starts OFF: release the I2C pins until we need them */
  if (xSemaphoreTake(xI2CMutex, portMAX_DELAY) == pdTRUE)
  {
    (void)HAL_I2C_DeInit(&hi2c1);
    Sensor_PowerOff();
    (void)xSemaphoreGive(xI2CMutex);
  }

  next = xTaskGetTickCount();

  for (;;)
  {
    (void)Acquire(&dev, &sample);
    (void)xQueueSend(xDataQueue, &sample, pdMS_TO_TICKS(10));

    /* Wait until the next period OR until an event arrives.
     * While everybody waits, the IDLE task puts the CPU to sleep. */
    next += pdMS_TO_TICKS(period_ms);
    now = xTaskGetTickCount();
    wait = ((int32_t)(next - now) > 0) ? (next - now) : 0U;

    ev = xEventGroupWaitBits(xSysEvent,
                             EVT_PARAM_UPDATED | EVT_SAMPLE_NOW,
                             pdTRUE,    /* clear bits on exit       */
                             pdFALSE,   /* any bit is enough        */
                             wait);

    if ((ev & EVT_PARAM_UPDATED) != 0U)
    {
      (void)xQueueReceive(xParamQueue, &period_ms, 0);
    }
    if ((ev & (EVT_PARAM_UPDATED | EVT_SAMPLE_NOW)) != 0U)
    {
      next = xTaskGetTickCount();             /* restart timing from now */
    }
  }
}

/* ========================================================================= */
/*  ProcessTask - filtering, calibration, framing                            */
/* ========================================================================= */
static void ProcessTask(void *arg)
{
  SensorSample_t s;
  TxFrame_t frame;
  uint8_t pl[DATA_PAYLOAD_LEN];
  int32_t  bufT[APP_FILTER_LEN];
  uint32_t bufH[APP_FILTER_LEN];
  uint32_t bufP[APP_FILTER_LEN];
  uint32_t bufL[APP_FILTER_LEN];
  uint8_t  cntE = 0U, posE = 0U;   /* valid BME280 samples in the buffers */
  uint8_t  cntL = 0U, posL = 0U;   /* valid BH1750 samples in the buffer  */
  uint16_t seq = 0U;
  int32_t  sumT, temp;
  uint32_t sumH, sumP, sumL, hum_q10, press, light;
  int32_t  hum;
  uint8_t  i;

  (void)arg;

  for (;;)
  {
    if (xQueueReceive(xDataQueue, &s, portMAX_DELAY) != pdPASS)
    {
      continue;
    }

    temp = 0;
    hum = 0;
    press = 0U;
    light = 0U;

    /* 1) Moving-average filter over the last APP_FILTER_LEN valid samples.
     *    Each sensor is filtered separately, so one failing sensor does not
     *    corrupt the values of the other. */
    if ((s.status & DATA_STATUS_SENSOR_ERR) == 0U)
    {
      bufT[posE] = s.temp_c100;
      bufH[posE] = s.hum_q10;
      bufP[posE] = s.press_pa;
      posE = (uint8_t)((posE + 1U) % APP_FILTER_LEN);
      if (cntE < APP_FILTER_LEN) { cntE++; }

      sumT = 0; sumH = 0U; sumP = 0U;
      for (i = 0U; i < cntE; i++)
      {
        sumT += bufT[i];
        sumH += bufH[i];
        sumP += bufP[i];
      }
      temp    = sumT / (int32_t)cntE;
      hum_q10 = sumH / cntE;
      press   = sumP / cntE;

      /* 2) Unit conversion + calibration offsets */
      temp += APP_TEMP_OFFSET_C100;
      hum = (int32_t)((hum_q10 * 100U + 512U) / 1024U) + APP_HUM_OFFSET_C100; /* 0.01 %RH */
      if (hum < 0)       { hum = 0; }
      if (hum > 10000)   { hum = 10000; }
      if (temp > 32767)  { temp = 32767; }
      if (temp < -32768) { temp = -32768; }
    }

    if ((s.status & DATA_STATUS_LIGHT_ERR) == 0U)
    {
      bufL[posL] = s.light_x10;
      posL = (uint8_t)((posL + 1U) % APP_FILTER_LEN);
      if (cntL < APP_FILTER_LEN) { cntL++; }

      sumL = 0U;
      for (i = 0U; i < cntL; i++)
      {
        sumL += bufL[i];
      }
      light = (sumL / cntL + 5U) / 10U;          /* 0.1 lx -> 1 lx, rounded */
      if (light > 65535U) { light = 65535U; }
    }

    /* 3) Framing: seq | temp | hum | press | light | status */
    Put_U16(&pl[0], seq);
    Put_U16(&pl[2], (uint16_t)(int16_t)temp);
    Put_U16(&pl[4], (uint16_t)hum);
    Put_U32(&pl[6], press);
    Put_U16(&pl[10], (uint16_t)light);
    pl[12] = s.status;
    seq++;

    if (Proto_BuildFrame(FRAME_DATA, pl, DATA_PAYLOAD_LEN, &frame) > 0U)
    {
      (void)xQueueSend(xTxQueue, &frame, pdMS_TO_TICKS(50));
    }
  }
}

/* ========================================================================= */
/*  UART interrupt callbacks (called by HAL from USART2_IRQHandler)          */
/* ========================================================================= */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  BaseType_t woken = pdFALSE;

  if (huart->Instance == USART2)
  {
    if (xQueueSendFromISR(xRxQueue, &s_rxByte, &woken) == pdPASS)  /* data   */
    {
      (void)xSemaphoreGiveFromISR(xRxSem, &woken);                  /* signal */
    }
    Uart_StartRx();                                                 /* re-arm */
    portYIELD_FROM_ISR(woken);
  }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART2)
  {
    /* overrun / framing / noise error: HAL already stopped reception */
    Uart_StartRx();
  }
}

/* ========================================================================= */
/*  Low power: tickless idle hooks (see FreeRTOSConfig.h USER CODE section)  */
/* ========================================================================= */
/* Called by FreeRTOS with interrupts disabled just before WFI.
 * TIM6 (HAL time base) interrupts every 1 ms and would wake the CPU at once,
 * so it is stopped during sleep. USART2 keeps running and wakes the CPU. */
void PreSleepProcessing(uint32_t ulExpectedTime)
{
  (void)ulExpectedTime;
  HAL_SuspendTick();
}

void PostSleepProcessing(uint32_t ulExpectedTime)
{
  (void)ulExpectedTime;
  HAL_ResumeTick();
}
