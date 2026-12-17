/**
  ******************************************************************************
  * @file    protocol.h
  * @brief   Serial frame protocol between the terminal and the host computer.
  *
  *  Frame format (all multi-byte fields little-endian):
  *
  *    +------+------+-----+-----+-------------------+------+
  *    | 0xAA | 0x55 | CMD | LEN | PAYLOAD (LEN B)   | CRC8 |
  *    +------+------+-----+-----+-------------------+------+
  *
  *    HEAD : 0xAA 0x55 (2 bytes)  - marks the start of a frame
  *    CMD  : command / frame type (1 byte)
  *    LEN  : number of payload bytes, 0..PROTO_MAX_PAYLOAD (1 byte)
  *    CRC8 : CRC-8 (poly 0x07, init 0x00) over CMD, LEN and PAYLOAD
  *
  *  Host -> Terminal commands:
  *    0x10 SET_PERIOD  payload: [period_s u8]  (1..60 s)
  *    0x11 GET_PERIOD  payload: none
  *    0x12 SAMPLE_NOW  payload: none
  *
  *  Terminal -> Host frames:
  *    0x01 DATA   payload (13 B): seq u16 | temp i16 (0.01 degC) |
  *                                hum u16 (0.01 %RH) | press u32 (Pa) |
  *                                light u16 (lx) | status u8
  *    0x80 ACK    payload (3 B) : cmd u8 | result u8 | value u8
  ******************************************************************************
  */
#ifndef PROTOCOL_H
#define PROTOCOL_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

#define PROTO_HEAD1            0xAAU
#define PROTO_HEAD2            0x55U
#define PROTO_MAX_PAYLOAD      16U
#define PROTO_OVERHEAD         5U      /* HEAD1 HEAD2 CMD LEN CRC */
#define PROTO_MAX_FRAME        (PROTO_MAX_PAYLOAD + PROTO_OVERHEAD)

/* Host -> Terminal */
#define CMD_SET_PERIOD         0x10U
#define CMD_GET_PERIOD         0x11U
#define CMD_SAMPLE_NOW         0x12U

/* Terminal -> Host */
#define FRAME_DATA             0x01U
#define FRAME_ACK              0x80U
#define DATA_PAYLOAD_LEN       13U

/* ACK result codes */
#define ACK_OK                 0x00U
#define ACK_BAD_PARAM          0x01U
#define ACK_UNKNOWN_CMD        0x02U
#define ACK_CRC_ERROR          0x03U
#define ACK_BUSY               0x04U

/* Status bits inside a DATA frame */
#define DATA_STATUS_OK         0x00U
#define DATA_STATUS_SENSOR_ERR 0x01U   /* bit 0: BME280 (T, RH, P) failed */
#define DATA_STATUS_LIGHT_ERR  0x02U   /* bit 1: BH1750 (light) failed    */

/* A complete frame, ready to be sent (used in xTxQueue) */
typedef struct
{
  uint8_t len;                        /* total number of bytes in buf */
  uint8_t buf[PROTO_MAX_FRAME];
} TxFrame_t;

/* A decoded command from the host (used in xCmdQueue) */
typedef struct
{
  uint8_t cmd;
  uint8_t len;
  uint8_t payload[PROTO_MAX_PAYLOAD];
} CmdMsg_t;

/* Receive state machine */
typedef enum
{
  PS_WAIT_HEAD1 = 0,
  PS_WAIT_HEAD2,
  PS_WAIT_CMD,
  PS_WAIT_LEN,
  PS_PAYLOAD,
  PS_WAIT_CRC
} ProtoState_t;

typedef struct
{
  ProtoState_t state;
  uint8_t      idx;
  CmdMsg_t     msg;
} ProtoParser_t;

/* Parse results */
#define PROTO_IN_PROGRESS      0
#define PROTO_FRAME_OK         1
#define PROTO_FRAME_CRC_ERR   (-1)

uint8_t Proto_CRC8(const uint8_t *data, uint16_t len);
uint8_t Proto_BuildFrame(uint8_t cmd, const uint8_t *payload, uint8_t len, TxFrame_t *out);

void    Proto_ParserReset(ProtoParser_t *p);
int     Proto_ParserBusy(const ProtoParser_t *p);
int     Proto_ParseByte(ProtoParser_t *p, uint8_t byte, CmdMsg_t *out);

#ifdef __cplusplus
}
#endif

#endif /* PROTOCOL_H */
