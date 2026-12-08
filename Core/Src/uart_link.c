/* UART 링크 계층 - uart_link.h 참고 */
#include "main.h"
#include "uart_link.h"

#define STX  0x02u
#define ETX  0x03u
#define ACK  0x79u
#define NACK 0x1Fu
#define RXDMA_SIZE 512u        /* circular: HT/TC 인터럽트가 256 B 씩 반으로 나눔 = RX 핑퐁 */
#define Q_SIZE     16384u      /* 2의 거듭제곱. 슬라이딩 윈도우: 262 B 프레임 W 개가 한꺼번에 와도 담음 (W <= 32 → 8.4 KB) */
#define FRAME_TIMEOUT_MS 200u

static UART_HandleTypeDef *hu;

/* 책의 UART 원형 큐: RX 이벤트 ISR 이 넣고(head) main 이 뺀다(tail) */
typedef struct {
  uint8_t buf[Q_SIZE];
  volatile uint16_t head, tail;
} UARTCircBufTyp;
static UARTCircBufTyp rxQ;
static uint8_t rxDma[RXDMA_SIZE];
static uint16_t rxOld;
static uint8_t frm[LINK_FRAME_MAX];

static uint8_t txBuf[2][LINK_TX_MAX];
static uint16_t txLen[2];
static uint8_t txFull[2], txW, txR, txSending;
static volatile uint8_t txBusy;

/* ---------- RX 원형 큐 ---------- */
static void QueuePutByte(uint8_t b)
{
  uint16_t n = (rxQ.head + 1u) & (Q_SIZE - 1u);
  if (n != rxQ.tail) { rxQ.buf[rxQ.head] = b; rxQ.head = n; }   /* 가득 차면 버림 → 그 프레임은 체크섬에서 걸러짐 */
}
static uint16_t QueueCount(void)        { return (uint16_t)((rxQ.head - rxQ.tail) & (Q_SIZE - 1u)); }
static uint8_t  QueuePeek(uint16_t i)   { return rxQ.buf[(rxQ.tail + i) & (Q_SIZE - 1u)]; }
static void     QueueDrop(uint16_t n)   { rxQ.tail = (uint16_t)((rxQ.tail + n) & (Q_SIZE - 1u)); }

HAL_StatusTypeDef Link_Start(UART_HandleTypeDef *huart)
{
  hu = huart;
  return HAL_UARTEx_ReceiveToIdle_DMA(hu, rxDma, RXDMA_SIZE);
}

/* ---------- TX 핑퐁: main 이 한 버퍼를 채우는 동안 DMA 가 다른 버퍼를 보낸다 ---------- */
uint8_t *Link_TxAlloc(void) { return txFull[txW] ? NULL : txBuf[txW]; }

void Link_TxPump(void)
{
  if (txBusy) return;
  if (txSending) { txFull[txR] = 0; txR ^= 1u; txSending = 0; }
  if (txFull[txR]) {
    txBusy = txSending = 1;
    if (HAL_UART_Transmit_DMA(hu, txBuf[txR], txLen[txR]) != HAL_OK) txBusy = txSending = 0;   /* 다음 루프에서 재시도 */
  }
}

/* f[1..n] = payload. 책 형식대로 STX, ETX, CHK(payload 합) 를 붙여 보낸다 */
void Link_TxFrame(uint8_t *f, uint16_t n)
{
  uint8_t c = 0;
  uint16_t i;

  f[0] = STX;
  for (i = 1; i <= n; i++) c += f[i];
  f[n + 1u] = ETX;
  f[n + 2u] = c;
  txLen[txW] = n + 3u;
  txFull[txW] = 1;
  txW ^= 1u;
  Link_TxPump();
}

void Link_Ack(uint8_t idx)
{
  uint8_t *f = Link_TxAlloc();
  if (f) { f[1] = ACK; f[2] = idx; Link_TxFrame(f, 2); }
}

void Link_Nack(uint8_t idx)
{
  uint8_t *f = Link_TxAlloc();
  if (f) { f[1] = NACK; f[2] = idx; Link_TxFrame(f, 2); }
}

/* ---------- 프레임 해석 (책: STX '0' 채널 ... ETX CHK) ---------- */
uint8_t Link_RxParse(void)
{
  static uint32_t t0;
  static uint8_t waiting;
  uint16_t n, i, len = 0;
  uint8_t c = 0, ok, h[LINK_PEEK];

  while (QueueCount() && QueuePeek(0) != STX) QueueDrop(1);
  n = QueueCount();
  if (n == 0u) { waiting = 0; return 0; }
  if (n >= 3u) {
    for (i = 0; i < LINK_PEEK && i < n; i++) h[i] = QueuePeek(i);
    len = (h[1] == '0') ? App_FrameLen(h, i) : 0u;
    if (len == 0u) { QueueDrop(1); return 1; }    /* STX 로 보인 잡음: 다시 맞춤 */
  }
  if (len == 0u || n < len) {                     /* 아직 도착 중 (LINK_LEN_MORE 도 여기로) */
    if (!waiting) { waiting = 1; t0 = HAL_GetTick(); }
    else if (HAL_GetTick() - t0 > FRAME_TIMEOUT_MS) {   /* 끊긴 프레임/PC 재시작: 비우고 다운로드도 끝내 다시 맞춘다 */
      QueueDrop(n);
      App_OnTimeout();
      waiting = 0;
      return 1;
    }
    return 0;
  }
  waiting = 0;
  if (QueuePeek(len - 2u) != ETX) { QueueDrop(1); return 1; }
  if (!Link_TxAlloc()) return 0;                  /* 응답 보낼 버퍼가 빌 때까지 프레임을 큐에 둔다 */
  for (i = 0; i < len; i++) {
    frm[i] = QueuePeek(i);
    if (i > 0u && i < len - 2u) c += frm[i];
  }
  if (c != frm[len - 1u]) { QueueDrop(len); return 1; }   /* 깨진 프레임: 응답 없이 버려 PC 가 재전송하게 한다 */
  ok = App_Dispatch(frm);
  if (ok) QueueDrop(len);
  return ok;
}

/* ---------- HAL 콜백 ---------- */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
  if (huart != hu) return;
  /* Size = circular 버퍼 안의 현재 위치(HT=256, TC=512, IDLE=그 사이).
   * TC 뒤에 IDLE 이 Size=512 로 한 번 더 오므로 rxOld 를 0 으로 되돌리지 않는다 (ST 예제 방식) */
  if (Size != rxOld) {
    if (Size < rxOld) {
      while (rxOld < RXDMA_SIZE) QueuePutByte(rxDma[rxOld++]);
      rxOld = 0;
    }
    while (rxOld < Size) QueuePutByte(rxDma[rxOld++]);
  }
  gEvent = 1;
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart != hu) return;
  txBusy = 0;
  gEvent = 1;
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart != hu) return;
  /* DMA 수신 중엔 모든 UART 오류(ORE/FE/NE)가 수신을 멈춘다 → 다시 시작. 잃은 바이트는 PC 재전송으로 복구 */
  if (huart->RxState == HAL_UART_STATE_READY) {
    rxOld = 0;
    HAL_UARTEx_ReceiveToIdle_DMA(hu, rxDma, RXDMA_SIZE);
  }
  if (huart->gState == HAL_UART_STATE_READY) txBusy = 0;   /* TX DMA 오류: 그 프레임은 버림 */
  gEvent = 1;
}
