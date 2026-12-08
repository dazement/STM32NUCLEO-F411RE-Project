/* 호스트 시뮬레이션: 실제 Core/Src/uart_link.c + app.c + bmp_gray.c 를 HAL/플래시 대역과 함께 빌드한다.
 * Python(test_link_sim.py)이 ctypes 로 sim_rx / sim_step 을 불러 PC ↔ MCU 프로토콜을 확인한다.
 *
 * - UART RX: 512 B circular DMA 를 흉내 내 HT/TC/IDLE 이벤트로 HAL_UARTEx_RxEventCallback 호출
 * - UART TX: DMA 한 번 = 프레임 하나. sim_step 이 꺼내 주고 TxCplt 콜백을 부른다
 * - baud: HAL_UART_Init 이 정한 값을 sim_baud 로 알려 준다. PC 쪽 baud 와 다르면 Python 이 바이트를 깨뜨린다
 * - 부팅은 MX_USART2_UART_Init 처럼 115200, oversampling 16, PCLK1 50 MHz
 * - 플래시: 4 MiB 메모리. NOR 처럼 쓰기는 AND(지우기 없이 쓰면 틀린 값), 섹터 첫 페이지면 그 섹터를 지움.
 *   바쁜 시간은 실제 시계 기준 (페이지 쓰기 / 섹터 지우기 / 읽기 바이트당) */
#include <string.h>
#include <time.h>
#include "main.h"
#include "uart_link.h"
#include "app.h"
#include "spi_flash.h"

volatile uint8_t gEvent;

static UART_HandleTypeDef huart = { { 115200u, UART_OVERSAMPLING_16 }, HAL_UART_STATE_READY, HAL_UART_STATE_READY };
static uint32_t lineBaud = 115200u;   /* 실제로 회선에 걸린 baud (HAL_UART_Init 때 정해짐) */
static uint8_t rxOn;
static uint8_t *rxBuf;
static uint16_t rxSize, rxPos;
static const uint8_t *txPtr;
static uint16_t txN;
static uint8_t txPending;

static uint8_t mem[FLASH_BYTES];
static uint64_t busyUntil;
static uint32_t pageUs = 400, eraseUs = 40000;   /* W25Q32 typical: 페이지 쓰기 0.4 ms, 4 KB 지우기 45 ms */
static uint8_t flashErr;
static uint32_t writes, erases, badWrites;

static uint64_t NowUs(void)
{
  struct timespec t;
  clock_gettime(CLOCK_MONOTONIC, &t);
  return (uint64_t)t.tv_sec * 1000000u + (uint64_t)t.tv_nsec / 1000u;
}

uint32_t HAL_GetTick(void) { return (uint32_t)(NowUs() / 1000u); }
uint32_t HAL_RCC_GetPCLK1Freq(void) { return 50000000u; }

HAL_StatusTypeDef HAL_UART_Init(UART_HandleTypeDef *h)
{
  lineBaud = h->Init.BaudRate;
  return HAL_OK;
}

HAL_StatusTypeDef HAL_UART_Abort(UART_HandleTypeDef *h)
{
  (void)h;
  rxOn = 0;
  txPending = 0;
  return HAL_OK;
}

HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef *h, const uint8_t *p, uint16_t n)
{
  (void)h;
  if (txPending) return HAL_BUSY;
  txPtr = p;
  txN = n;
  txPending = 1;
  return HAL_OK;
}

HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *h, uint8_t *p, uint16_t n)
{
  (void)h;
  rxBuf = p;
  rxSize = n;
  rxPos = 0;
  rxOn = 1;
  return HAL_OK;
}

/* ---------- 플래시 대역 ---------- */
uint8_t Flash_Busy(void) { return NowUs() < busyUntil; }
uint8_t Flash_Error(void) { return flashErr; }

HAL_StatusTypeDef Flash_ReadID(uint8_t *buf)
{
  if (Flash_Busy()) return HAL_BUSY;
  buf[1] = 0xEF; buf[2] = 0x40; buf[3] = 0x16;
  flashErr = 0;
  busyUntil = NowUs() + 10u;
  return HAL_OK;
}

HAL_StatusTypeDef Flash_Read(uint32_t addr, uint8_t *buf, uint16_t len)
{
  if (Flash_Busy()) return HAL_BUSY;
  if (addr > FLASH_BYTES || len > FLASH_BYTES - addr) return HAL_ERROR;
  memcpy(buf + FLASH_HDR, mem + addr, len);
  flashErr = 0;
  busyUntil = NowUs() + len * 13u / 10u;   /* 6.25 MHz SPI ≈ 1.3 µs/B */
  return HAL_OK;
}

HAL_StatusTypeDef Flash_WritePage(uint32_t addr, uint8_t *buf)
{
  uint32_t i, us = pageUs;

  if (Flash_Busy()) return HAL_BUSY;
  if ((addr & (FLASH_PAGE - 1u)) || addr >= FLASH_BYTES) { badWrites++; return HAL_ERROR; }
  if ((addr & 0xFFFu) == 0u) { memset(mem + addr, 0xFF, 0x1000); us += eraseUs; erases++; }   /* spi_flash.c 와 같은 규칙 */
  for (i = 0; i < FLASH_PAGE; i++) mem[addr + i] &= buf[FLASH_HDR + i];
  writes++;
  flashErr = 0;
  busyUntil = NowUs() + us;
  return HAL_OK;
}

/* ---------- Python 에서 부르는 함수 ---------- */
int sim_init(uint32_t page_us, uint32_t erase_us)
{
  pageUs = page_us;
  eraseUs = erase_us;
  memset(mem, 0xA5, sizeof mem);   /* 지우지 않고 쓰면 AND 결과가 틀려서 드러나게 */
  return Link_Start(&huart) == HAL_OK ? 0 : -1;
}

/* PC → MCU 바이트 n 개 도착: circular DMA 에 쓰고 HT/TC 마다, 끝에 IDLE 이벤트 */
void sim_rx(const uint8_t *p, int n)
{
  if (!rxOn) return;
  while (n-- > 0) {
    rxBuf[rxPos++] = *p++;
    if (rxPos == rxSize / 2u) HAL_UARTEx_RxEventCallback(&huart, rxPos);                    /* HT */
    else if (rxPos == rxSize) { HAL_UARTEx_RxEventCallback(&huart, rxSize); rxPos = 0; }   /* TC */
  }
  HAL_UARTEx_RxEventCallback(&huart, rxPos ? rxPos : rxSize);                               /* IDLE (TC 직후면 Size = 512) */
}

/* main 루프 한 바퀴 (WFI 자리에서 돌아옴). 끝난 TX DMA 가 있으면 그 프레임을 out 에 복사하고 길이 반환.
 * *did = 할 일이 있었는지 (0 이면 실제 보드는 여기서 잠듦) */
int sim_step(uint8_t *out, int *did)
{
  int n = 0;
  uint8_t d;

  gEvent = 0;
  Link_Poll();
  d = Link_RxParse();
  d |= App_Poll();
  if (txPending) {
    memcpy(out, txPtr, txN);
    n = txN;
    txPending = 0;
    HAL_UART_TxCpltCallback(&huart);
  }
  *did = d || n || gEvent;
  return n;
}

const uint8_t *sim_mem(void) { return mem; }
uint32_t sim_baud(void) { return lineBaud; }
uint32_t sim_stat(int which) { return which == 0 ? writes : which == 1 ? erases : badWrites; }
