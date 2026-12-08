/* SPI NOR 플래시 (W25Qxx 계열, SPI mode 3, CS = GPIO) - 책 SJ_SPI_FlashMEM_Lib 의 논블로킹 포팅.
 * 모든 함수는 전송을 "시작"만 하고 바로 돌아온다. 끝은 Flash_Busy()==0, 실패는 Flash_Error() 로 본다.
 * 한 번에 작업 하나만 받는다(바쁘면 HAL_BUSY).
 *
 * 연결: Flash_Init 에 SPI·타이머 핸들, CS 핀, 완료 알림 함수를 넘긴다. HAL 콜백은 main.c 가 갖고
 * 아래 Flash_Spi* / Flash_TimElapsed 로 넘긴다 (자기 핸들이 아니면 무시).
 * 칩: JEDEC ID 로 spi_flash.c 의 chips[] 표에서 찾는다. 모르는 칩이면 Flash_Chip() == NULL 이고
 * 읽기/쓰기는 HAL_ERROR (ID 읽기와 클럭 변경은 됨 → 배선 확인용) */
#ifndef SPI_FLASH_H
#define SPI_FLASH_H

#include "stm32f4xx_hal.h"

#define FLASH_HDR     4u        /* 버퍼 앞 4 B = 명령+주소 자리. 데이터는 buf + FLASH_HDR 부터 */
#define FLASH_PAGE    256u      /* 페이지 쓰기 단위 = 버퍼 크기. 표의 page 가 이것과 다른 칩은 받지 않음 */
#define FLASH_TICK_US 10u       /* Flash_Init 에 넘기는 타이머의 1 틱 (TIM3: 100 MHz / 1000, 16 비트 ARR) */

/* 칩마다 다른 값. 대기 시간은 데이터시트 typ(첫 WIP 확인) / max(넘으면 실패) / 그 뒤 확인 간격 */
typedef struct {
  uint8_t  id[3];                         /* JEDEC: 제조사, 메모리 타입, 용량 */
  uint32_t size;                          /* 전체 바이트 (block 의 배수) */
  uint32_t page;                          /* 페이지 쓰기 단위 */
  uint32_t block;                         /* 지우기 단위 (2 의 거듭제곱) */
  uint8_t  eraseCmd;                      /* block 을 지우는 명령 */
  uint32_t pageTypUs, pageMaxUs, pagePollUs;
  uint32_t eraseTypUs, eraseMaxUs, erasePollUs;
} FlashChip;

/* notify = 작업이 끝나거나 실패했을 때 (ISR 에서 불림, 플래그만 세울 것).
 * 부팅 확인: JEDEC ID 읽기를 시작한다. 끝나면 Flash_Chip() 이 정해진다 (Flash_ReadID 가 끝날 때마다 다시 확인) */
HAL_StatusTypeDef Flash_Init(SPI_HandleTypeDef *hspi, TIM_HandleTypeDef *htim,
                             GPIO_TypeDef *csPort, uint16_t csPin, void (*notify)(void));
const FlashChip *Flash_Chip(void);        /* 알아본 칩 또는 NULL */

uint8_t Flash_Busy(void);
uint8_t Flash_Error(void);
HAL_StatusTypeDef Flash_ReadID(uint8_t *buf);                            /* buf[4], JEDEC ID = buf[1..3] */
HAL_StatusTypeDef Flash_Read(uint32_t addr, uint8_t *buf, uint16_t len); /* 결과 = buf + FLASH_HDR */
/* FLASH_PAGE B (buf + FLASH_HDR) 를 addr 페이지에 쓴다.
 * shortcut: 블록(chip->block)의 첫 페이지일 때만 그 블록을 지운다 → 블록 시작부터 순서대로 쓸 때만 맞음.
 * 마지막 블록의 나머지(이미지 끝 ~ 블록 끝)도 지워진다. 임의 위치 쓰기가 필요해지면 Erase 를 따로 노출할 것 */
HAL_StatusTypeDef Flash_WritePage(uint32_t addr, uint8_t *buf);
/* SPI2 클럭 = PCLK1(50 MHz) / div. div = 2, 4, 8 (25 / 12.5 / 6.25 MHz). 플래시가 idle 일 때만 (아니면 HAL_BUSY) */
HAL_StatusTypeDef Flash_SetClockDiv(uint8_t div);

/* main.c 의 HAL 콜백이 그대로 넘긴다 */
void Flash_SpiTxCplt(SPI_HandleTypeDef *hspi);
void Flash_SpiTxRxCplt(SPI_HandleTypeDef *hspi);
void Flash_SpiError(SPI_HandleTypeDef *hspi);
void Flash_TimElapsed(TIM_HandleTypeDef *htim);

#endif
