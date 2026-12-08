/* 호스트 시뮬레이션용 HAL 대역: uart_link.c / app.c 가 쓰는 것만. 실제 동작은 sim.c */
#ifndef STM32F4XX_HAL_H
#define STM32F4XX_HAL_H

#include <stdint.h>
#include <stddef.h>

typedef enum { HAL_OK = 0, HAL_ERROR = 1, HAL_BUSY = 2, HAL_TIMEOUT = 3 } HAL_StatusTypeDef;

#define HAL_UART_STATE_READY 0x20u
#define UART_OVERSAMPLING_16 0x0000u
#define UART_OVERSAMPLING_8  0x8000u

typedef struct {
  uint32_t BaudRate, OverSampling;
} UART_InitTypeDef;

typedef struct {
  UART_InitTypeDef Init;
  uint32_t gState, RxState;
} UART_HandleTypeDef;

/* CRC 장치: CRC-32 (0x04C11DB7), 초기값 0xFFFFFFFF, 32 비트 워드 MSB 먼저 */
typedef struct { uint32_t dr; } CRC_HandleTypeDef;
#define __HAL_CRC_DR_RESET(h) ((h)->dr = 0xFFFFFFFFu)
uint32_t HAL_CRC_Accumulate(CRC_HandleTypeDef *hcrc, uint32_t pBuffer[], uint32_t BufferLength);

uint32_t HAL_GetTick(void);
uint32_t HAL_RCC_GetPCLK1Freq(void);
HAL_StatusTypeDef HAL_UART_Init(UART_HandleTypeDef *huart);
HAL_StatusTypeDef HAL_UART_Abort(UART_HandleTypeDef *huart);
HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef *huart, const uint8_t *p, uint16_t n);
HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *huart, uint8_t *p, uint16_t n);

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size);
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart);
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart);

#endif
