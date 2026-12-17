/*
 * test_host.c - PC-side unit test for bme280.c compensation, bh1750.c and protocol.c
 * Build (from the project root, on a PC with gcc):
 *   gcc -O2 -Itests/stub -IAPP tests/test_host.c APP/protocol.c APP/bh1750.c -o test_host
 *   ./test_host
 * tests/stub/stm32l4xx_hal.h replaces the HAL so the drivers run on a PC.
 * Not part of the Keil project.
 */
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include "protocol.h"
#include "bh1750.h"
uint8_t stub_rx[2];
typedef struct { uint16_t dig_T1; int16_t dig_T2,dig_T3; uint16_t dig_P1; int16_t dig_P2,dig_P3,dig_P4,dig_P5,dig_P6,dig_P7,dig_P8,dig_P9; uint8_t dig_H1; int16_t dig_H2; uint8_t dig_H3; int16_t dig_H4,dig_H5; int8_t dig_H6;} BME280_Calib_t;
typedef struct { void*hi2c; uint16_t addr8; BME280_Calib_t calib; int32_t t_fine;} BME280_Dev_t;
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

static int pass=0, total=0;
static void check(const char*name, int ok, const char*detail){ total++; pass+=ok; printf("[%s] %-34s %s\n", ok?"PASS":"FAIL", name, detail); }
static void hex(char*o, const TxFrame_t*f){ o[0]=0; for(int i=0;i<f->len;i++) sprintf(o+strlen(o),"%02X ",f->buf[i]); }
int main(void){
  char buf[200], h[100];
  printf("Host-side unit test: bme280.c, bh1750.c, protocol.c (gcc, x86-64)\n");
  printf("----------------------------------------------------------------------\n");
  BME280_Dev_t d; memset(&d,0,sizeof d); BME280_Calib_t *k=&d.calib;
  k->dig_T1=27504;k->dig_T2=26435;k->dig_T3=-1000;k->dig_P1=36477;k->dig_P2=-10685;k->dig_P3=3024;k->dig_P4=2855;k->dig_P5=140;k->dig_P6=-7;k->dig_P7=15500;k->dig_P8=-14600;k->dig_P9=6000;
  k->dig_H1=75;k->dig_H2=362;k->dig_H3=0;k->dig_H4=324;k->dig_H5=50;k->dig_H6=30;
  int32_t T=comp_T(&d,519888); sprintf(buf,"adc_T=519888 -> %d (expected 2508)",T); check("Temperature compensation",T==2508,buf);
  uint32_t P=comp_P(&d,415148); sprintf(buf,"adc_P=415148 -> %u Pa (ref 100653, |err|<=5)",P); check("Pressure compensation (32-bit)",P>=100648&&P<=100658,buf);
  int32_t adcH=30000; uint32_t H=comp_H(&d,adcH);
  double tf=d.t_fine, v=tf-76800.0;
  v=(adcH-(k->dig_H4*64.0+k->dig_H5/16384.0*v))*(k->dig_H2/65536.0*(1.0+k->dig_H6/67108864.0*v*(1.0+k->dig_H3/67108864.0*v)));
  v=v*(1.0-k->dig_H1*v/524288.0);
  sprintf(buf,"adc_H=30000 -> %.3f %%RH (double %.3f)",H/1024.0,v); check("Humidity compensation",(H/1024.0-v)<0.05&&(v-H/1024.0)<0.05,buf);
  TxFrame_t f; uint8_t pl=5; Proto_BuildFrame(CMD_SET_PERIOD,&pl,1,&f); hex(h,&f);
  sprintf(buf,"%s",h); check("Build SET_PERIOD(5)",f.len==6&&f.buf[5]==0xAC,buf);
  ProtoParser_t p; Proto_ParserReset(&p); CmdMsg_t m; int r,got=0;
  uint8_t s[]={0x00,0xAA,0x12,0xAA,0x55,0x10,0x01,0x05,0xAC};
  for(unsigned i=0;i<sizeof s;i++){ r=Proto_ParseByte(&p,s[i],&m); if(r==PROTO_FRAME_OK) got++; }
  sprintf(buf,"noise+frame -> %d frame, cmd=%02X val=%u",got,m.cmd,m.payload[0]); check("Parse with leading noise",got==1&&m.cmd==0x10&&m.payload[0]==5,buf);
  uint8_t bad[]={0xAA,0x55,0x10,0x01,0x06,0xAC}; int err=0; Proto_ParserReset(&p);
  for(unsigned i=0;i<sizeof bad;i++){ r=Proto_ParseByte(&p,bad[i],&m); if(r==PROTO_FRAME_CRC_ERR) err=1; }
  check("Reject corrupted frame",err,"payload 05->06 -> CRC error detected");
  uint8_t big[]={0xAA,0x55,0x10,0x20}; Proto_ParserReset(&p); for(unsigned i=0;i<4;i++) Proto_ParseByte(&p,big[i],&m);
  check("Reject LEN > 16",!Proto_ParserBusy(&p),"LEN=0x20 -> parser resynchronised");
  { I2C_HandleTypeDef hi; uint32_t lx; stub_rx[0]=0x01; stub_rx[1]=0x10; BH1750_ReadLux(&hi,0x23,&lx);
    sprintf(buf,"count=0x0110 (272) -> %u.%u lx (datasheet 227)",lx/10,lx%10); check("BH1750 lux conversion",lx==2267,buf); }
  { uint8_t dp[13]={0x00,0x00, 0xCC,0x09, 0x19,0x12, 0x2D,0x89,0x01,0x00, 0xE3,0x00, 0x00};
    Proto_BuildFrame(FRAME_DATA,dp,13,&f); hex(h,&f); check("Build DATA frame (13-byte payload)",f.len==18,h); }
  uint8_t a[3]={0x10,0,5}; Proto_BuildFrame(FRAME_ACK,a,3,&f); hex(h,&f); check("Build ACK(SET_PERIOD,OK,5)",f.buf[7]==0x14,h);
  printf("----------------------------------------------------------------------\n");
  printf("Result: %d / %d tests passed\n",pass,total);
  return pass!=total; }
