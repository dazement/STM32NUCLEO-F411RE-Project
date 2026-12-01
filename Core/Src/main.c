/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <string.h>
#include "spi_flash.h"
#include "bmp_gray.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define STX  0x02u
#define ETX  0x03u
#define ACK  0x79u
#define NACK 0x1Fu
#define RXDMA_SIZE 512u        /* circular: HT/TC 인터럽트가 256 B 씩 반으로 나눔 = RX 핑퐁 */
#define Q_SIZE     2048u       /* 2의 거듭제곱 */
#define FRAME_MAX  262u        /* STX '0''8' idx data[256] ETX CHK */
#define TX_MAX     264u        /* 회색 프레임 STX '0''9' idxH idxL data[256] ETX CHK = 263 */
#define FRAME_TIMEOUT_MS 200u
#define ROW_MAX    6144u       /* shortcut: 24-bit 한 행 6144 B(폭 2048 px)까지만. 더 넓은 이미지는 행을 나눠 읽도록 바꿀 것 */
#define GQ_SIZE    8192u       /* 2의 거듭제곱: 회색 헤더 1078 B + 행 여러 개 */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
CRC_HandleTypeDef hcrc;

SPI_HandleTypeDef hspi2;
DMA_HandleTypeDef hdma_spi2_rx;
DMA_HandleTypeDef hdma_spi2_tx;

TIM_HandleTypeDef htim3;

UART_HandleTypeDef huart2;
DMA_HandleTypeDef hdma_usart2_rx;
DMA_HandleTypeDef hdma_usart2_tx;

/* USER CODE BEGIN PV */
volatile uint8_t gEvent;

/* 책의 UART 원형 큐: RX 이벤트 ISR 이 넣고(head) main 이 뺀다(tail) */
typedef struct {
  uint8_t buf[Q_SIZE];
  volatile uint16_t head, tail;
} UARTCircBufTyp;
static UARTCircBufTyp rxQ;
static uint8_t rxDma[RXDMA_SIZE];
static uint16_t rxOld;
static uint8_t frm[FRAME_MAX];

static uint8_t txBuf[2][TX_MAX];
static uint16_t txLen[2];
static uint8_t txFull[2], txW, txR, txSending;
static volatile uint8_t txBusy;

static struct { uint8_t active, finishing, pre; uint32_t addr, left; } dl;
static uint8_t page[2][FLASH_HDR + FLASH_PAGE];
static uint32_t pageAddr[2];
static uint8_t pageFull[2], pageW, pageR, pageWriting;

enum { RB_IDLE, RB_HDR, RB_ROWS };
static struct { uint8_t state, reading; uint16_t idx; uint32_t base, next, conv; BmpInfo bi; } rb;
static uint8_t row[2][FLASH_HDR + ROW_MAX];
static uint8_t rowState[2];   /* 0 비었음, 1 DMA 읽는 중, 2 변환 대기 */
static uint8_t gq[GQ_SIZE];
static uint32_t gqHead, gqTail;

static uint8_t idBuf[4], idPending;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_SPI2_Init(void);
static void MX_CRC_Init(void);
static void MX_TIM3_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* ---------- RX 원형 큐 ---------- */
static void QueuePutByte(uint8_t b)
{
  uint16_t n = (rxQ.head + 1u) & (Q_SIZE - 1u);
  if (n != rxQ.tail) { rxQ.buf[rxQ.head] = b; rxQ.head = n; }   /* 가득 차면 버림 → 그 프레임은 체크섬에서 걸러짐 */
}
static uint16_t QueueCount(void)        { return (uint16_t)((rxQ.head - rxQ.tail) & (Q_SIZE - 1u)); }
static uint8_t  QueuePeek(uint16_t i)   { return rxQ.buf[(rxQ.tail + i) & (Q_SIZE - 1u)]; }
static void     QueueDrop(uint16_t n)   { rxQ.tail = (uint16_t)((rxQ.tail + n) & (Q_SIZE - 1u)); }

/* ---------- TX 핑퐁: main 이 한 버퍼를 채우는 동안 DMA 가 다른 버퍼를 보낸다 ---------- */
static uint8_t *TxAlloc(void) { return txFull[txW] ? NULL : txBuf[txW]; }

static void TxPump(void)
{
  if (txBusy) return;
  if (txSending) { txFull[txR] = 0; txR ^= 1u; txSending = 0; }
  if (txFull[txR]) {
    txBusy = txSending = 1;
    if (HAL_UART_Transmit_DMA(&huart2, txBuf[txR], txLen[txR]) != HAL_OK) txBusy = txSending = 0;   /* 다음 루프에서 재시도 */
  }
}

/* f[1..n] = payload. 책 형식대로 STX, ETX, CHK(payload 합) 를 붙여 보낸다 */
static void TxFrame(uint8_t *f, uint16_t n)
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

static void ForPCDataACK(uint8_t idx)
{
  uint8_t *f = TxAlloc();
  if (f) { f[1] = ACK; f[2] = idx; TxFrame(f, 2); }
}

static void ForPCDataNACK(uint8_t idx)
{
  uint8_t *f = TxAlloc();
  if (f) { f[1] = NACK; f[2] = idx; TxFrame(f, 2); }
}

static uint32_t Be32(const uint8_t *p)   /* 책의 FileSize 조립은 [9]<<16 오타가 있었음 */
{
  return (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3];
}

/* ---------- Ch0: JEDEC ID (배선 확인) ---------- */
static uint8_t Ch0Func(void)
{
  if (dl.active || rb.state || idPending) { ForPCDataNACK('0'); return 1; }
  if (Flash_Busy()) return 0;
  if (Flash_ReadID(idBuf) != HAL_OK) ForPCDataNACK('0');
  else idPending = 1;
  return 1;
}

static uint8_t IdStep(void)
{
  uint8_t *f;

  if (!idPending || Flash_Busy() || (f = TxAlloc()) == NULL) return 0;
  idPending = 0;
  if (Flash_Error()) { ForPCDataNACK('0'); return 1; }
  f[1] = '0';
  f[2] = '0';
  memcpy(f + 3, idBuf + 1, 3);
  TxFrame(f, 5);
  return 1;
}

/* ---------- Ch8: PC → 플래시 다운로드 (책 Channel8Func) ---------- */
static void DlAbort(void)
{
  dl.active = dl.finishing = 0;
  pageFull[0] = pageFull[1] = 0;   /* 쓰고 있던 페이지는 DlStep 이 끝까지 마무리 */
}

static uint8_t Ch8Start(const uint8_t *f)
{
  uint32_t addr = Be32(f + 6), size = Be32(f + 10);

  if (rb.state || idPending) { ForPCDataNACK(f[5]); return 1; }
  if (pageWriting) return 0;   /* 취소된 쓰기가 끝날 때까지 프레임을 큐에 둔다 */
  if (f[4] != 0x31u || f[5] != 0u || (addr & 0xFFFu) || addr >= FLASH_BYTES || size == 0u || size > FLASH_BYTES - addr) {
    ForPCDataNACK(f[5]);
    return 1;
  }
  dl.active = 1;
  dl.finishing = 0;
  dl.pre = 0;
  dl.addr = addr;
  dl.left = size;
  pageW = pageR = 0;
  ForPCDataACK(0);
  return 1;
}

static uint8_t Ch8Data(const uint8_t *f)
{
  uint8_t idx = f[3];

  if (idx == dl.pre) {                       /* ACK 가 늦거나 사라져 PC 가 재전송: 다시 쓰지 않고 ACK 만 */
    if (!dl.finishing) ForPCDataACK(idx);
    return 1;
  }
  if (idx != (uint8_t)(dl.pre + 1u)) { ForPCDataNACK(idx); DlAbort(); return 1; }   /* 255 → 0 넘김 포함 */
  if (pageFull[pageW]) return 0;             /* 두 페이지 모두 사용 중(섹터 지우는 중): 큐에 두고 나중에 ACK */
  memcpy(page[pageW] + FLASH_HDR, f + 4, FLASH_PAGE);
  pageAddr[pageW] = dl.addr;
  pageFull[pageW] = 1;
  pageW ^= 1u;
  dl.addr += FLASH_PAGE;
  dl.left -= (dl.left < FLASH_PAGE) ? dl.left : FLASH_PAGE;
  dl.pre = idx;
  if (dl.left == 0u) dl.finishing = 1;       /* 마지막 ACK 는 모든 페이지가 플래시에 들어간 뒤 */
  else ForPCDataACK(idx);                    /* 빈 페이지에 복사했으니 바로 ACK → 다음 프레임 수신과 쓰기가 겹친다 */
  return 1;
}

static uint8_t DlStep(void)
{
  if (pageWriting) {
    if (Flash_Busy()) return 0;
    pageWriting = 0;
    pageFull[pageR] = 0;
    pageR ^= 1u;
    if (Flash_Error() && dl.active) { DlAbort(); ForPCDataNACK(dl.pre); }
    return 1;
  }
  if (pageFull[pageR]) {
    if (Flash_Busy()) return 0;
    if (Flash_WritePage(pageAddr[pageR], page[pageR]) != HAL_OK) { DlAbort(); ForPCDataNACK(dl.pre); return 1; }
    pageWriting = 1;
    return 1;
  }
  if (dl.finishing && TxAlloc()) {
    dl.active = dl.finishing = 0;
    ForPCDataACK(dl.pre);
    return 1;
  }
  return 0;
}

/* ---------- Ch9: 플래시 → 흑백 변환 → PC ---------- */
static void GqPut(const uint8_t *p, uint32_t n)
{
  while (n--) gq[gqHead++ & (GQ_SIZE - 1u)] = *p++;
}

static uint8_t Ch9Func(const uint8_t *f)
{
  if (dl.active || rb.state || idPending) { ForPCDataNACK('9'); return 1; }
  if (Flash_Busy()) return 0;
  rb.base = Be32(f + 3);
  if (rb.base > FLASH_BYTES - BMP_HDR || Flash_Read(rb.base, row[0], BMP_HDR) != HAL_OK) { ForPCDataNACK('9'); return 1; }
  rb.state = RB_HDR;
  return 1;
}

static uint8_t RbStep(void)
{
  uint8_t did = 0, *f, *p;
  uint16_t i;

  if (rb.state == RB_HDR) {
    if (Flash_Busy() || !TxAlloc()) return 0;
    rb.state = RB_IDLE;
    if (Flash_Error() || Bmp_Parse(row[0] + FLASH_HDR, &rb.bi) != 0 || rb.bi.strideIn > ROW_MAX
        || rb.bi.off + (uint64_t)rb.bi.strideIn * rb.bi.rows > FLASH_BYTES - rb.base) {
      ForPCDataNACK('9');
      return 1;
    }
    ForPCDataACK('9');
    Bmp_GrayHeader(&rb.bi, row[1]);   /* row[1] 은 아직 비어 있으니 헤더 조립 자리로 씀 */
    gqHead = gqTail = 0;
    GqPut(row[1], GRAY_HDR);
    rb.next = rb.conv = 0;
    rb.idx = 0;
    rb.reading = 0;
    rowState[0] = rowState[1] = 0;
    rb.state = RB_ROWS;
    return 1;
  }
  if (rb.state != RB_ROWS) return 0;

  if (rb.reading && !Flash_Busy()) {                           /* 한 행 DMA 읽기 끝 */
    if (Flash_Error()) { rb.state = RB_IDLE; ForPCDataNACK('9'); return 1; }
    rowState[(rb.next - 1u) & 1u] = 2;
    rb.reading = 0;
    did = 1;
  }
  if (!rb.reading && rb.next < rb.bi.rows && rowState[rb.next & 1u] == 0u) {   /* 다음 행을 다른 버퍼로 읽기 시작 */
    if (Flash_Read(rb.base + rb.bi.off + rb.next * rb.bi.strideIn, row[rb.next & 1u], (uint16_t)rb.bi.strideIn) != HAL_OK) {
      rb.state = RB_IDLE;
      ForPCDataNACK('9');
      return 1;
    }
    rowState[rb.next & 1u] = 1;
    rb.reading = 1;
    rb.next++;
    did = 1;
  }
  if (rb.conv < rb.bi.rows && rowState[rb.conv & 1u] == 2u && GQ_SIZE - (gqHead - gqTail) >= rb.bi.strideOut) {
    p = row[rb.conv & 1u] + FLASH_HDR;                         /* DMA 가 다음 행을 읽는 동안 이 행을 변환 */
    Bmp_GrayRow(p, rb.bi.w, rb.bi.strideOut);
    GqPut(p, rb.bi.strideOut);
    rowState[rb.conv & 1u] = 0;
    rb.conv++;
    did = 1;
  }
  /* 256 B 씩 잘라 프레임으로. 마지막 프레임은 0 으로 채움(PC 는 bfSize 만큼만 저장) */
  while ((gqHead - gqTail >= FLASH_PAGE || (rb.conv == rb.bi.rows && gqHead != gqTail)) && (f = TxAlloc()) != NULL) {
    f[1] = '0';
    f[2] = '9';
    f[3] = (uint8_t)(rb.idx >> 8);
    f[4] = (uint8_t)rb.idx;
    for (i = 0; i < FLASH_PAGE; i++) f[5u + i] = (gqHead != gqTail) ? gq[gqTail++ & (GQ_SIZE - 1u)] : 0u;
    TxFrame(f, 4u + FLASH_PAGE);
    rb.idx++;
    did = 1;
  }
  if (rb.conv == rb.bi.rows && gqHead == gqTail) { rb.state = RB_IDLE; did = 1; }
  return did;
}

/* ---------- 프레임 해석 (책: STX '0' 채널 ... ETX CHK) ---------- */
static uint16_t FrameLen(uint8_t ch)
{
  switch (ch) {
  case '0': return 5u;                            /* STX '0''0' ETX CHK */
  case '8': return dl.active ? FRAME_MAX : 16u;   /* 데이터 / 시작(0x20 0x31 idx Addr[4] Size[4]) */
  case '9': return 9u;                            /* STX '0''9' Addr[4] ETX CHK */
  default:  return 0u;
  }
}

static uint8_t RxParse(void)
{
  static uint32_t t0;
  static uint8_t waiting;
  uint16_t n, i, len = 0;
  uint8_t c = 0, ok;

  while (QueueCount() && QueuePeek(0) != STX) QueueDrop(1);
  n = QueueCount();
  if (n == 0u) { waiting = 0; return 0; }
  if (n >= 3u) {
    len = (QueuePeek(1) == '0') ? FrameLen(QueuePeek(2)) : 0u;
    if (len == 0u) { QueueDrop(1); return 1; }    /* STX 로 보인 잡음: 다시 맞춤 */
  }
  if (len == 0u || n < len) {                     /* 아직 도착 중 */
    if (!waiting) { waiting = 1; t0 = HAL_GetTick(); }
    else if (HAL_GetTick() - t0 > FRAME_TIMEOUT_MS) {   /* 끊긴 프레임/PC 재시작: 비우고 다운로드도 끝내 다시 맞춘다 */
      QueueDrop(n);
      DlAbort();
      waiting = 0;
      return 1;
    }
    return 0;
  }
  waiting = 0;
  if (QueuePeek(len - 2u) != ETX) { QueueDrop(1); return 1; }
  if (!TxAlloc()) return 0;                       /* 응답 보낼 버퍼가 빌 때까지 프레임을 큐에 둔다 */
  for (i = 0; i < len; i++) {
    frm[i] = QueuePeek(i);
    if (i > 0u && i < len - 2u) c += frm[i];
  }
  if (c != frm[len - 1u]) { QueueDrop(len); return 1; }   /* 깨진 프레임: 응답 없이 버려 PC 가 재전송하게 한다 */
  switch (frm[2]) {
  case '0': ok = Ch0Func(); break;
  case '8': ok = dl.active ? Ch8Data(frm) : Ch8Start(frm); break;
  default:  ok = Ch9Func(frm); break;
  }
  if (ok) QueueDrop(len);
  return ok;
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_USART2_UART_Init();
  MX_SPI2_Init();
  MX_CRC_Init();
  MX_TIM3_Init();
  /* USER CODE BEGIN 2 */
  HAL_DBGMCU_EnableDBGSleepMode();   /* __WFI() 로 자는 동안에도 디버거 연결 유지 */
  if (HAL_UARTEx_ReceiveToIdle_DMA(&huart2, rxDma, RXDMA_SIZE) != HAL_OK) Error_Handler();

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    uint8_t did;

    gEvent = 0;
    TxPump();
    did = RxParse();
    did |= DlStep();
    did |= RbStep();
    did |= IdStep();
    __disable_irq();
    if (!did && !gEvent) __WFI();   /* 할 일 없으면 다음 인터럽트까지 잠 (SysTick 때문에 최소 1 ms 마다 깸) */
    __enable_irq();
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_BYPASS;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 100;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief CRC Initialization Function
  * @param None
  * @retval None
  */
static void MX_CRC_Init(void)
{

  /* USER CODE BEGIN CRC_Init 0 */

  /* USER CODE END CRC_Init 0 */

  /* USER CODE BEGIN CRC_Init 1 */

  /* USER CODE END CRC_Init 1 */
  hcrc.Instance = CRC;
  if (HAL_CRC_Init(&hcrc) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CRC_Init 2 */

  /* USER CODE END CRC_Init 2 */

}

/**
  * @brief SPI2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI2_Init(void)
{

  /* USER CODE BEGIN SPI2_Init 0 */

  /* USER CODE END SPI2_Init 0 */

  /* USER CODE BEGIN SPI2_Init 1 */

  /* USER CODE END SPI2_Init 1 */
  /* SPI2 parameter configuration*/
  hspi2.Instance = SPI2;
  hspi2.Init.Mode = SPI_MODE_MASTER;
  hspi2.Init.Direction = SPI_DIRECTION_2LINES;
  hspi2.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi2.Init.CLKPolarity = SPI_POLARITY_HIGH;
  hspi2.Init.CLKPhase = SPI_PHASE_2EDGE;
  hspi2.Init.NSS = SPI_NSS_SOFT;
  hspi2.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_8;
  hspi2.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi2.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi2.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi2.Init.CRCPolynomial = 10;
  if (HAL_SPI_Init(&hspi2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI2_Init 2 */

  /* USER CODE END SPI2_Init 2 */

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 99;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 99;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Stream3_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream3_IRQn, 2, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream3_IRQn);
  /* DMA1_Stream4_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream4_IRQn, 2, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream4_IRQn);
  /* DMA1_Stream5_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream5_IRQn, 1, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream5_IRQn);
  /* DMA1_Stream6_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream6_IRQn, 1, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream6_IRQn);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(SPI2_CS_GPIO_Port, SPI2_CS_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin : B1_Pin */
  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : LD2_Pin */
  GPIO_InitStruct.Pin = LD2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LD2_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : SPI2_CS_Pin */
  GPIO_InitStruct.Pin = SPI2_CS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(SPI2_CS_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
  if (huart != &huart2) return;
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
  if (huart != &huart2) return;
  txBusy = 0;
  gEvent = 1;
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart != &huart2) return;
  /* DMA 수신 중엔 모든 UART 오류(ORE/FE/NE)가 수신을 멈춘다 → 다시 시작. 잃은 바이트는 PC 재전송으로 복구 */
  if (huart->RxState == HAL_UART_STATE_READY) {
    rxOld = 0;
    HAL_UARTEx_ReceiveToIdle_DMA(&huart2, rxDma, RXDMA_SIZE);
  }
  if (huart->gState == HAL_UART_STATE_READY) txBusy = 0;   /* TX DMA 오류: 그 프레임은 버림 */
  gEvent = 1;
}

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
