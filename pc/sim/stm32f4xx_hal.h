/* 호스트 테스트용 HAL 대역: uart_link.c / app.c / spi_flash.c 가 쓰는 것만.
 * 실제 동작은 sim.c (UART, CRC + spi_flash.h API 대역) 또는 test_spi_flash.c (SPI, TIM, GPIO) */
#ifndef STM32F4XX_HAL_H
#define STM32F4XX_HAL_H

#include <stdint.h>
#include <stddef.h>

typedef enum { HAL_OK = 0, HAL_ERROR = 1, HAL_BUSY = 2, HAL_TIMEOUT = 3 } HAL_StatusTypeDef;

#define HAL_UART_STATE_READY   0x20u
#define HAL_UART_STATE_BUSY_RX 0x22u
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

/* GPIO / SPI / TIM: spi_flash.h 선언과 spi_flash.c 가 쓰는 것 */
typedef struct { uint32_t odr; } GPIO_TypeDef;
typedef enum { GPIO_PIN_RESET = 0, GPIO_PIN_SET } GPIO_PinState;
void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState s);

#define SPI_BAUDRATEPRESCALER_2 0x00u
#define SPI_BAUDRATEPRESCALER_4 0x08u
#define SPI_BAUDRATEPRESCALER_8 0x10u
typedef struct { uint32_t BaudRatePrescaler; } SPI_InitTypeDef;
typedef struct { SPI_InitTypeDef Init; } SPI_HandleTypeDef;
HAL_StatusTypeDef HAL_SPI_Init(SPI_HandleTypeDef *hspi);
HAL_StatusTypeDef HAL_SPI_Transmit_IT(SPI_HandleTypeDef *hspi, const uint8_t *p, uint16_t n);
HAL_StatusTypeDef HAL_SPI_Transmit_DMA(SPI_HandleTypeDef *hspi, const uint8_t *p, uint16_t n);
HAL_StatusTypeDef HAL_SPI_TransmitReceive_IT(SPI_HandleTypeDef *hspi, const uint8_t *tx, uint8_t *rx, uint16_t n);
HAL_StatusTypeDef HAL_SPI_TransmitReceive_DMA(SPI_HandleTypeDef *hspi, const uint8_t *tx, uint8_t *rx, uint16_t n);

#define TIM_FLAG_UPDATE 0x1u
typedef struct { uint32_t arr, cnt, sr; } TIM_HandleTypeDef;
#define __HAL_TIM_SET_AUTORELOAD(h, v) ((h)->arr = (v))
#define __HAL_TIM_SET_COUNTER(h, v)    ((h)->cnt = (v))
#define __HAL_TIM_CLEAR_FLAG(h, f)     ((h)->sr &= ~(uint32_t)(f))
HAL_StatusTypeDef HAL_TIM_Base_Start_IT(TIM_HandleTypeDef *htim);
HAL_StatusTypeDef HAL_TIM_Base_Stop_IT(TIM_HandleTypeDef *htim);

#endif
