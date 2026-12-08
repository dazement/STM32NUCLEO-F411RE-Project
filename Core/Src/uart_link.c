/* UART 링크 계층 - uart_link.h 참고 */
#include "uart_link.h"

#define STX  0x02u
#define ETX  0x03u
#define ACK  0x79u
#define NACK 0x1Fu
#define RXDMA_SIZE 512u        /* circular: HT/TC 인터럽트가 256 B 씩 반으로 나눔 = RX 핑퐁 */
#define Q_SIZE     32768u      /* 2의 거듭제곱 (head/tail 은 uint16_t). 슬라이딩 윈도우: 262 B 프레임 W 개가 한꺼번에 와도 담음 (W <= 64 → 16.8 KB) */
#define FRAME_TIMEOUT_MS 200u

static UART_HandleTypeDef *hu;
static void (*notify)(void);
static uint32_t bootBaud, bootOver, newBaud, newOver, lastAct;
static uint8_t switchPending;
static volatile uint8_t rxStopped;         /* 오류/전환 뒤 RX DMA 재시작이 실패했을 때 Link_Poll 에서 재시도 */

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

static void Notify(void) { if (notify) notify(); }

/* RX DMA 가 멈춰 있으면(RxState READY) 다시 시작. 실패하면 rxStopped 로 남겨 Link_Poll 이 재시도.
 * 이미 돌고 있으면(재시도 직전에 ISR 의 Link_Error 가 먼저 다시 시작) 건드리지 않는다:
 * 돌고 있는 DMA 에 rxOld = 0 을 하면 다음 RX 이벤트가 버퍼 앞부분을 큐에 또 넣고, HAL_BUSY 로 rxStopped 가 매번 다시 서서 계속 반복된다 */
static void RxRestart(void)
{
  rxStopped = 0;
  if (hu->RxState != HAL_UART_STATE_READY) return;
  rxOld = 0;
  if (HAL_UARTEx_ReceiveToIdle_DMA(hu, rxDma, RXDMA_SIZE) != HAL_OK) rxStopped = 1;
}

HAL_StatusTypeDef Link_Start(UART_HandleTypeDef *huart, void (*rxtx)(void))
{
  hu = huart;
  notify = rxtx;
  bootBaud = hu->Init.BaudRate;
  bootOver = hu->Init.OverSampling;
  return HAL_UARTEx_ReceiveToIdle_DMA(hu, rxDma, RXDMA_SIZE);
}

/* ---------- baud 전환 ---------- */
uint8_t Link_BaudOk(uint32_t baud, uint8_t over8)
{
  uint32_t pclk = HAL_RCC_GetPCLK1Freq(), d, actual, err;
  uint32_t maxD = over8 ? 32767u : 65535u;   /* BRR DIV_Mantissa 12 비트(최대 4095): OVER8 = 4095*8+7, OVER16 = 4095*16+15 */

  if (over8 > 1u || baud < 1200u || baud > pclk / (over8 ? 8u : 16u)) return 0;   /* USARTDIV >= 1 */
  d = (pclk + baud / 2u) / baud;              /* BRR 을 분수 포함 정수로 본 값: actual = pclk / d (oversampling 8/16 공통) */
  if (d > maxD) return 0;
  actual = pclk / d;
  err = actual > baud ? actual - baud : baud - actual;
  return (uint64_t)err * 1000u <= (uint64_t)baud * 20u;
}

void Link_SetBaud(uint32_t baud, uint8_t over8)
{
  newBaud = baud;
  newOver = over8 ? UART_OVERSAMPLING_8 : UART_OVERSAMPLING_16;
  switchPending = 1;
}

/* TX 가 다 비었을 때만 부른다. HAL_UART_Abort 는 DMA 스트림이 멈출 때까지 잠깐(수 µs) 기다린다 */
static void ApplyBaud(uint32_t baud, uint32_t over)
{
  HAL_UART_Abort(hu);
  hu->Init.BaudRate = baud;
  hu->Init.OverSampling = over;
  if (HAL_UART_Init(hu) != HAL_OK && baud != bootBaud) {   /* 실패하면 부팅 baud 로 */
    hu->Init.BaudRate = bootBaud;
    hu->Init.OverSampling = bootOver;
    HAL_UART_Init(hu);
  }
  rxQ.tail = rxQ.head;                       /* 전환 중 들어온 깨진 바이트는 버림 */
  RxRestart();                               /* Abort + Init 뒤라 RxState READY */
  lastAct = HAL_GetTick();
}

/* ---------- TX 핑퐁: main 이 한 버퍼를 채우는 동안 DMA 가 다른 버퍼를 보낸다 ---------- */
uint8_t *Link_TxAlloc(void) { return txFull[txW] ? NULL : txBuf[txW]; }

static void TxPump(void)
{
  if (txBusy) return;
  if (txSending) { txFull[txR] = 0; txR ^= 1u; txSending = 0; }
  if (txFull[txR]) {
    txBusy = txSending = 1;
    if (HAL_UART_Transmit_DMA(hu, txBuf[txR], txLen[txR]) != HAL_OK) txBusy = txSending = 0;   /* 다음 루프에서 재시도 */
    else lastAct = HAL_GetTick();
  }
}

void Link_Poll(void)
{
  uint8_t txIdle;

  if (rxStopped) RxRestart();
  TxPump();
  txIdle = !txBusy && !txFull[0] && !txFull[1];
  if (!txIdle) return;
  if (switchPending) {                       /* ACK 가 다 나간 뒤 바꾼다 */
    switchPending = 0;
    ApplyBaud(newBaud, newOver);
  } else if ((hu->Init.BaudRate != bootBaud || hu->Init.OverSampling != bootOver)
             && HAL_GetTick() - lastAct > LINK_REVERT_MS) {
    ApplyBaud(bootBaud, bootOver);           /* PC 가 사라짐: 부팅 baud 로 돌아가 다시 연결받는다 */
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
  TxPump();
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

uint8_t Link_FrameAt(const uint8_t *h, uint16_t len)
{
  uint8_t c = 0;
  uint16_t i;

  for (i = 1; i + 2u < len; i++) c += h[i];
  return h[len - 2u] == ETX && h[len - 1u] == c;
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
    if (len == 0u) { QueueDrop(1); waiting = 0; return 1; }    /* STX 로 보인 잡음: 타이머도 함께 초기화 */
  }
  if (len == 0u || n < len) {                     /* 아직 도착 중 (LINK_LEN_MORE 도 여기로) */
    if (!waiting) { waiting = 1; t0 = HAL_GetTick(); }
    else if (HAL_GetTick() - t0 > FRAME_TIMEOUT_MS) {   /* 끊긴 프레임: 큐만 비운다. 업로드는 PC 가 확인된 다음 번호부터 재전송 */
      QueueDrop(n);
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
  if (ok) { QueueDrop(len); lastAct = HAL_GetTick(); }
  return ok;
}

/* ---------- main.c 의 HAL 콜백에서 넘어옴 ---------- */
void Link_RxEvent(UART_HandleTypeDef *huart, uint16_t Size)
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
  Notify();
}

void Link_TxCplt(UART_HandleTypeDef *huart)
{
  if (huart != hu) return;
  txBusy = 0;
  Notify();
}

void Link_Error(UART_HandleTypeDef *huart)
{
  if (huart != hu) return;
  /* DMA 수신 중엔 모든 UART 오류(ORE/FE/NE)가 수신을 멈춘다 → 다시 시작. 잃은 바이트는 PC 재전송으로 복구 */
  RxRestart();                               /* RxState READY(수신이 멈춤)일 때만 */
  if (huart->gState == HAL_UART_STATE_READY) txBusy = 0;   /* TX DMA 오류: 그 프레임은 버림 */
  Notify();
}
