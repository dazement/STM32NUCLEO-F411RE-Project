/* W25Q32 SPI 플래시 (SPI2 mode 3, CS = PC6) - 책 SJ_SPI_FlashMEM_Lib 의 논블로킹 포팅.
 * 모든 함수는 전송을 "시작"만 하고 바로 돌아온다. 끝은 Flash_Busy()==0, 실패는 Flash_Error() 로 본다.
 * 한 번에 작업 하나만 받는다(바쁘면 HAL_BUSY). */
#ifndef SPI_FLASH_H
#define SPI_FLASH_H

#include "stm32f4xx_hal.h"

#define FLASH_HDR   4u          /* 버퍼 앞 4 B = 명령+주소 자리. 데이터는 buf + FLASH_HDR 부터 */
#define FLASH_PAGE  256u
#define FLASH_BYTES 0x400000u   /* 4 MiB */

uint8_t Flash_Busy(void);
uint8_t Flash_Error(void);
HAL_StatusTypeDef Flash_ReadID(uint8_t *buf);                            /* buf[4], JEDEC ID = buf[1..3] */
HAL_StatusTypeDef Flash_Read(uint32_t addr, uint8_t *buf, uint16_t len); /* 결과 = buf + FLASH_HDR */
/* 256 B (buf + FLASH_HDR) 를 addr 페이지에 쓴다.
 * shortcut: 4 KB 섹터의 첫 페이지일 때만 그 섹터를 지운다 → 섹터 시작부터 순서대로 쓸 때만 맞음. 임의 위치 쓰기가 필요해지면 Erase 를 따로 노출할 것 */
HAL_StatusTypeDef Flash_WritePage(uint32_t addr, uint8_t *buf);

#endif
