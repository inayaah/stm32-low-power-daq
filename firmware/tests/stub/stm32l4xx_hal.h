/* host stub for unit tests */
#include <stdint.h>
typedef int HAL_StatusTypeDef;
#define HAL_OK 0
#define HAL_ERROR 1
typedef struct { int dummy; } I2C_HandleTypeDef;
extern uint8_t stub_rx[2];
static inline HAL_StatusTypeDef HAL_I2C_Master_Transmit(I2C_HandleTypeDef*h,uint16_t a,uint8_t*d,uint16_t n,uint32_t t){(void)h;(void)a;(void)d;(void)n;(void)t;return HAL_OK;}
static inline HAL_StatusTypeDef HAL_I2C_Master_Receive(I2C_HandleTypeDef*h,uint16_t a,uint8_t*d,uint16_t n,uint32_t t){(void)h;(void)a;(void)t;for(int i=0;i<n;i++)d[i]=stub_rx[i];return HAL_OK;}
