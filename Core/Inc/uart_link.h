/* UART 링크 계층: RX 원형 큐, TX 핑퐁, 프레임(STX payload ETX CHK) 조립/해석.
 * 채널별 처리는 모르고, 아래 App_* 훅으로 app.c 에 넘긴다. */
#ifndef UART_LINK_H
#define UART_LINK_H

#include "stm32f4xx_hal.h"

#define LINK_FRAME_MAX 262u    /* 가장 긴 수신 프레임: STX '0''8' idx data[256] ETX CHK */
#define LINK_TX_MAX    264u    /* 가장 긴 송신 프레임: STX '0''9' idxH idxL data[256] ETX CHK = 263 */

HAL_StatusTypeDef Link_Start(UART_HandleTypeDef *huart);   /* DMA 수신 시작 */
void     Link_TxPump(void);                 /* 채워진 TX 버퍼가 있고 UART 가 비면 DMA 송신 시작 */
uint8_t  Link_RxParse(void);                /* 큐에서 프레임 하나를 꺼내 App_Dispatch 로. 1 = 할 일 있었음 */

uint8_t *Link_TxAlloc(void);                /* 빈 TX 버퍼 (payload = f[1..]) 또는 NULL */
void     Link_TxFrame(uint8_t *f, uint16_t n);   /* f[1..n] 에 STX/ETX/CHK 를 붙여 송신 */
void     Link_Ack(uint8_t idx);
void     Link_Nack(uint8_t idx);

/* app.c 가 구현하는 훅 */
uint16_t App_FrameLen(uint8_t ch);          /* 채널 ch 의 전체 프레임 길이, 0 = 모르는 채널 */
uint8_t  App_Dispatch(const uint8_t *f);    /* 체크섬 통과한 프레임. 0 = 아직 처리 못함(큐에 남겨 다음에 다시) */
void     App_OnTimeout(void);               /* 프레임이 FRAME_TIMEOUT_MS 넘게 끊김 */

#endif
