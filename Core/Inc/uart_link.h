/* UART 링크 계층: RX 원형 큐, TX 핑퐁, 프레임(STX payload ETX CHK) 조립/해석, baud 전환.
 * 채널별 처리는 모르고, 아래 App_* 훅으로 app.c 에 넘긴다.
 *
 * 프레임이 FRAME_TIMEOUT_MS 넘게 끊기면 RX 큐만 비운다 (응용 상태는 그대로: PC 가 재전송으로 복구).
 * baud: 부팅은 MX_USART2_UART_Init 값(115200). Link_SetBaud 로 바꾸면, 바꾼 뒤 LINK_REVERT_MS 동안
 * 유효한 수신 프레임도 송신도 없을 때 부팅 baud 로 돌아간다 (PC 가 사라져도 리셋 없이 다시 연결).
 * HAL 콜백은 main.c 가 갖고 Link_RxEvent / Link_TxCplt / Link_Error 로 넘긴다 (자기 핸들이 아니면 무시). */
#ifndef UART_LINK_H
#define UART_LINK_H

#include "stm32f4xx_hal.h"

#define LINK_FRAME_MAX 262u    /* 가장 긴 수신 프레임: STX '0''8' idx data[256] ETX CHK */
#define LINK_TX_MAX    264u    /* 가장 긴 송신 프레임: STX '0''9' idxH idxL data[256] ETX CHK = 263 */
#define LINK_PEEK      16u     /* App_FrameLen 에 보여 주는 프레임 앞부분 바이트 수 (16 = 시작 프레임 전체) */
#ifndef LINK_REVERT_MS
#define LINK_REVERT_MS 5000u   /* 부팅 baud 가 아닐 때 이만큼 조용하면 부팅 baud 로 (PC 재전송 간격 2 s 보다 넉넉히) */
#endif
#define LINK_LEN_MORE  0xFFFFu /* App_FrameLen: 앞부분이 더 와야 길이를 정할 수 있음 */

/* DMA 수신 시작. 지금 baud 를 부팅 baud 로 기억. notify = 수신/송신 완료 때 (ISR 에서 불림, 플래그만 세울 것) */
HAL_StatusTypeDef Link_Start(UART_HandleTypeDef *huart, void (*notify)(void));
void     Link_Poll(void);                   /* main 루프: TX DMA 시작, 예약된 baud 전환/복귀 */
uint8_t  Link_RxParse(void);                /* 큐에서 프레임 하나를 꺼내 App_Dispatch 로. 1 = 할 일 있었음 */

uint8_t *Link_TxAlloc(void);                /* 빈 TX 버퍼 (payload = f[1..]) 또는 NULL */
void     Link_TxFrame(uint8_t *f, uint16_t n);   /* f[1..n] 에 STX/ETX/CHK 를 붙여 송신 */
void     Link_Ack(uint8_t idx);
void     Link_Nack(uint8_t idx);
uint8_t  Link_FrameAt(const uint8_t *h, uint16_t len);   /* h[0..len-1] 이 ETX/CHK 까지 맞는 프레임인가 */
uint8_t  Link_BaudOk(uint32_t baud, uint8_t over8);       /* PCLK1 로 만들 수 있고 오차 <= 2 % 인가 */
void     Link_SetBaud(uint32_t baud, uint8_t over8);      /* 보내던 프레임(예: ACK)을 다 보낸 뒤 전환 */

/* main.c 의 HAL 콜백이 그대로 넘긴다 */
void     Link_RxEvent(UART_HandleTypeDef *huart, uint16_t Size);   /* HAL_UARTEx_RxEventCallback */
void     Link_TxCplt(UART_HandleTypeDef *huart);                   /* HAL_UART_TxCpltCallback */
void     Link_Error(UART_HandleTypeDef *huart);                    /* HAL_UART_ErrorCallback */

/* app.c 가 구현하는 훅 */
/* 프레임 전체 길이. h = 프레임 앞 n 바이트 (h[0] = STX, h[1] = '0', h[2] = 채널, 3 <= n <= LINK_PEEK).
 * 0 = 모르는 채널, LINK_LEN_MORE = n < LINK_PEEK 라 아직 못 정함 */
uint16_t App_FrameLen(const uint8_t *h, uint16_t n);
uint8_t  App_Dispatch(const uint8_t *f);    /* 체크섬 통과한 프레임. 0 = 아직 처리 못함(큐에 남겨 다음에 다시) */

#endif
