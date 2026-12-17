/**
  ******************************************************************************
  * @file    protocol.c
  * @brief   Frame building, CRC-8 and a byte-by-byte receive state machine.
  *          No RTOS and no HAL inside: pure logic, easy to test on a PC.
  ******************************************************************************
  */
#include "protocol.h"
#include <string.h>

/* CRC-8, polynomial x^8 + x^2 + x + 1 (0x07), initial value 0x00 */
uint8_t Proto_CRC8(const uint8_t *data, uint16_t len)
{
  uint8_t crc = 0x00U;
  uint16_t i;
  uint8_t b;

  for (i = 0U; i < len; i++)
  {
    crc ^= data[i];
    for (b = 0U; b < 8U; b++)
    {
      if ((crc & 0x80U) != 0U)
      {
        crc = (uint8_t)((crc << 1) ^ 0x07U);
      }
      else
      {
        crc = (uint8_t)(crc << 1);
      }
    }
  }
  return crc;
}

/* Build a frame: AA 55 CMD LEN PAYLOAD CRC. Returns total length (0 = error). */
uint8_t Proto_BuildFrame(uint8_t cmd, const uint8_t *payload, uint8_t len, TxFrame_t *out)
{
  if (len > PROTO_MAX_PAYLOAD)
  {
    out->len = 0U;
    return 0U;
  }

  out->buf[0] = PROTO_HEAD1;
  out->buf[1] = PROTO_HEAD2;
  out->buf[2] = cmd;
  out->buf[3] = len;
  if ((len > 0U) && (payload != NULL))
  {
    memcpy(&out->buf[4], payload, len);
  }
  /* CRC covers CMD, LEN and PAYLOAD (starts at index 2) */
  out->buf[4U + len] = Proto_CRC8(&out->buf[2], (uint16_t)(2U + len));
  out->len = (uint8_t)(len + PROTO_OVERHEAD);
  return out->len;
}

void Proto_ParserReset(ProtoParser_t *p)
{
  p->state = PS_WAIT_HEAD1;
  p->idx = 0U;
}

/* True while we are in the middle of a frame (used for the inter-byte timeout) */
int Proto_ParserBusy(const ProtoParser_t *p)
{
  return (p->state != PS_WAIT_HEAD1) ? 1 : 0;
}

/*
 * Feed one received byte.
 * Returns PROTO_FRAME_OK when a full valid frame is in *out,
 *         PROTO_FRAME_CRC_ERR when a full frame had a bad CRC,
 *         PROTO_IN_PROGRESS otherwise.
 */
int Proto_ParseByte(ProtoParser_t *p, uint8_t byte, CmdMsg_t *out)
{
  int result = PROTO_IN_PROGRESS;
  uint8_t crc;

  switch (p->state)
  {
    case PS_WAIT_HEAD1:
      if (byte == PROTO_HEAD1) { p->state = PS_WAIT_HEAD2; }
      break;

    case PS_WAIT_HEAD2:
      if (byte == PROTO_HEAD2)      { p->state = PS_WAIT_CMD; }
      else if (byte == PROTO_HEAD1) { p->state = PS_WAIT_HEAD2; } /* AA AA 55 ... */
      else                          { p->state = PS_WAIT_HEAD1; }
      break;

    case PS_WAIT_CMD:
      p->msg.cmd = byte;
      p->state = PS_WAIT_LEN;
      break;

    case PS_WAIT_LEN:
      if (byte > PROTO_MAX_PAYLOAD)
      {
        Proto_ParserReset(p);           /* impossible length -> resync */
      }
      else
      {
        p->msg.len = byte;
        p->idx = 0U;
        p->state = (byte == 0U) ? PS_WAIT_CRC : PS_PAYLOAD;
      }
      break;

    case PS_PAYLOAD:
      p->msg.payload[p->idx++] = byte;
      if (p->idx >= p->msg.len) { p->state = PS_WAIT_CRC; }
      break;

    case PS_WAIT_CRC:
    {
      uint8_t tmp[2U + PROTO_MAX_PAYLOAD];
      tmp[0] = p->msg.cmd;
      tmp[1] = p->msg.len;
      memcpy(&tmp[2], p->msg.payload, p->msg.len);
      crc = Proto_CRC8(tmp, (uint16_t)(2U + p->msg.len));
      if (crc == byte)
      {
        *out = p->msg;
        result = PROTO_FRAME_OK;
      }
      else
      {
        result = PROTO_FRAME_CRC_ERR;
      }
      Proto_ParserReset(p);
      break;
    }

    default:
      Proto_ParserReset(p);
      break;
  }
  return result;
}
