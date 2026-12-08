/* 호스트 시뮬레이션: 실제 Core/Src/uart_link.c + app.c + bmp_gray.c 를 HAL/플래시 대역과 함께 빌드한다.
 * Python(test_link_sim.py)이 ctypes 로 sim_rx / sim_step 을 불러 PC ↔ MCU 프로토콜을 확인한다.
 *
 * - main.c 대신: Link_Start(&huart, Wake), HAL 콜백 자리에서 Link_RxEvent / Link_TxCplt 를 부른다
 * - UART RX: 512 B circular DMA 를 흉내 내 HT/TC/IDLE 이벤트마다 Link_RxEvent
 * - UART TX: DMA 한 번 = 프레임 하나. sim_step 이 꺼내 주고 Link_TxCplt
 * - baud: HAL_UART_Init 이 정한 값을 sim_baud 로 알려 준다. PC 쪽 baud 와 다르면 Python 이 바이트를 깨뜨린다
 * - 부팅은 MX_USART2_UART_Init 처럼 115200, oversampling 16, PCLK1 50 MHz
 * - 플래시: spi_flash.h API 대역 (spi_flash.c 자체는 test_spi_flash.c 가 확인). W25Q32 표 값, 4 MiB 메모리. NOR 처럼 쓰기는 AND(지우기 없이 쓰면 틀린 값), 64 KB 블록 첫 페이지면 그 블록을 지움
 *   (spi_flash.c 와 같은 규칙). 바쁜 시간은 실제 시계 기준 (페이지 쓰기 / 블록 지우기 / 읽기는 SPI 클럭에 비례)
 * - SPI 클럭: Flash_SetClockDiv(2/4/8). min_div 보다 빠르면(브레드보드 한계 흉내) 읽은 값이 깨진다
 * - CRC 장치: 비트 단위로 직접 계산 (PC 의 bmp_link.stm32_crc 와 따로 구현해 서로 확인)
 * - 고장 주입(테스트용): TX DMA 멈춤(두 TX 버퍼가 다 참), 플래시 쓰기/읽기 오류, RX DMA 재시작 실패, UART 오류 콜백,
 *   플래시 작업을 지금 끝내기. RxState 는 HAL 처럼: 수신 중 BUSY_RX, Abort/Init/오류/시작 실패 뒤 READY */
#include <string.h>
#include <time.h>
#include "stm32f4xx_hal.h"
#include "uart_link.h"
#include "app.h"
#include "spi_flash.h"

static volatile uint8_t gEvent;
static void Wake(void) { gEvent = 1; }
CRC_HandleTypeDef hcrc = { 0xFFFFFFFFu };
static uint32_t crcMisaligned;

/* Cortex-M 에서 uint32_t* 가 4 B 정렬이 아니면 정의되지 않은 동작 (LDM/LDRD 면 HardFault). PC 에선 그냥 읽히므로 세어서 테스트가 확인 */
uint32_t HAL_CRC_Accumulate(CRC_HandleTypeDef *h, uint32_t pBuffer[], uint32_t BufferLength)
{
  uint32_t i, b;

  if ((uintptr_t)pBuffer & 3u) crcMisaligned++;

  for (i = 0; i < BufferLength; i++) {
    h->dr ^= pBuffer[i];
    for (b = 0; b < 32u; b++) h->dr = (h->dr & 0x80000000u) ? (h->dr << 1) ^ 0x04C11DB7u : h->dr << 1;
  }
  return h->dr;
}

static UART_HandleTypeDef huart = { { 115200u, UART_OVERSAMPLING_16 }, HAL_UART_STATE_READY, HAL_UART_STATE_READY };
static uint32_t lineBaud = 115200u;   /* 실제로 회선에 걸린 baud (HAL_UART_Init 때 정해짐) */
static uint8_t rxOn;
static uint8_t *rxBuf;
static uint16_t rxSize, rxPos;
static const uint8_t *txPtr;
static uint16_t txN;
static uint8_t txPending, txHold;
static uint32_t rxFail;               /* 남은 HAL_UARTEx_ReceiveToIdle_DMA 실패 횟수 (DMA 시작 실패 흉내) */

/* spi_flash.c chips[] 의 W25Q32 와 같은 값 (실제 대기 시간은 sim_init 이 정함) */
static const FlashChip w25q32 = { {0xEF, 0x40, 0x16}, 0x400000u, 256u, 0x10000u, 0xD8u, 400u, 3000u, 100u, 150000u, 2000000u, 5000u };
#define SIM_BYTES 0x400000u
#define SIM_BLOCK 0x10000u
static uint8_t chipKnown = 1;
static uint8_t mem[SIM_BYTES];
static uint64_t busyUntil;
static uint32_t pageUs = 400, eraseUs = 150000;   /* W25Q32 typical: 페이지 쓰기 0.4 ms, 64 KB 블록 지우기 150 ms */
static uint8_t flashErr, spiDiv = 8, minDiv = 2;
static uint32_t writes, erases, badWrites, clockWhileBusy, rdFlip;
/* 페이지 쓰기 결과(Flash_Error)를 보기 전에 다른 플래시 작업을 시작한 횟수. app.c 는 DlStep 이 결과를 본 뒤(pageWriting = 0)에만
 * 다음 작업을 시작해야 함 → 0 이어야 정상 */
static uint8_t writeUnchecked;
static uint32_t opBeforeCheck;
static uint8_t writeErr, fastRead;    /* writeErr: 1 = 쓰기가 끝나면 오류, 2 = Flash_WritePage 가 바로 HAL_ERROR. fastRead: 읽기 0 µs */
static uint32_t readErrAt;            /* 0 이 아니면 그 번째 Flash_Read 가 오류로 끝남 */

static void FlashOp(void) { if (writeUnchecked) opBeforeCheck++; }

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
  h->gState = h->RxState = HAL_UART_STATE_READY;
  return HAL_OK;
}

HAL_StatusTypeDef HAL_UART_Abort(UART_HandleTypeDef *h)
{
  rxOn = 0;
  txPending = 0;
  h->gState = h->RxState = HAL_UART_STATE_READY;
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
  if (h->RxState != HAL_UART_STATE_READY) return HAL_BUSY;   /* HAL 과 같음: 이미 수신 중이면 DMA 를 건드리지 않음 */
  if (rxFail) { rxFail--; return HAL_ERROR; }                /* HAL_DMA_Start_IT 실패: RxState 는 READY 로 남음 */
  h->RxState = HAL_UART_STATE_BUSY_RX;
  rxBuf = p;
  rxSize = n;
  rxPos = 0;
  rxOn = 1;
  return HAL_OK;
}

/* ---------- 플래시 대역 ---------- */
const FlashChip *Flash_Chip(void) { return chipKnown ? &w25q32 : NULL; }
uint8_t Flash_Busy(void) { return NowUs() < busyUntil; }
uint8_t Flash_Error(void)
{
  if (!Flash_Busy()) writeUnchecked = 0;   /* 끝난 작업의 결과를 봄 */
  return flashErr;
}

/* SPI 가 배선 한계보다 빠르면 읽은 바이트 일부의 비트가 틀린다 (MISO 샘플링 실패 흉내) */
static void Noisy(uint8_t *p, uint32_t n)
{
  uint32_t i;

  if (spiDiv >= minDiv) return;
  for (i = 0; i < n; i += 7u) { rdFlip = rdFlip * 1103515245u + 12345u; p[i] ^= (uint8_t)(1u << ((rdFlip >> 16) & 7u)); }
}

HAL_StatusTypeDef Flash_ReadID(uint8_t *buf)
{
  if (Flash_Busy()) return HAL_BUSY;
  FlashOp();
  buf[1] = 0xEF; buf[2] = 0x40; buf[3] = 0x16;
  Noisy(buf + 1, 3);
  flashErr = 0;
  busyUntil = NowUs() + 10u;
  return HAL_OK;
}

HAL_StatusTypeDef Flash_Read(uint32_t addr, uint8_t *buf, uint16_t len)
{
  if (!chipKnown) return HAL_ERROR;   /* spi_flash.c 와 같음: 모르는 칩이면 읽기/쓰기 거부 */
  if (Flash_Busy()) return HAL_BUSY;
  if (addr > SIM_BYTES || len > SIM_BYTES - addr) return HAL_ERROR;
  FlashOp();
  memcpy(buf + FLASH_HDR, mem + addr, len);
  Noisy(buf + FLASH_HDR, len);
  flashErr = (readErrAt && --readErrAt == 0u);
  busyUntil = NowUs() + (fastRead ? 0u : (uint64_t)len * 8u * spiDiv / 50u);   /* 8 bit × div / 50 MHz */
  return HAL_OK;
}

HAL_StatusTypeDef Flash_WritePage(uint32_t addr, uint8_t *buf)
{
  uint32_t i, us = pageUs;

  if (!chipKnown) return HAL_ERROR;
  if (Flash_Busy()) return HAL_BUSY;
  if ((addr & (FLASH_PAGE - 1u)) || addr >= SIM_BYTES) { badWrites++; return HAL_ERROR; }
  FlashOp();
  if (writeErr == 2u) { flashErr = 1; return HAL_ERROR; }   /* spi_flash.c: WREN 전송 시작 실패 / WEL 확인 실패가 바로 끝난 경우 */
  if ((addr & (SIM_BLOCK - 1u)) == 0u) { memset(mem + addr, 0xFF, SIM_BLOCK); us += eraseUs; erases++; }   /* spi_flash.c 와 같은 규칙 */
  for (i = 0; i < FLASH_PAGE; i++) mem[addr + i] &= buf[FLASH_HDR + i];
  writes++;
  flashErr = writeErr == 1u;
  writeUnchecked = 1;
  busyUntil = NowUs() + us;
  return HAL_OK;
}

HAL_StatusTypeDef Flash_SetClockDiv(uint8_t div)
{
  if (div != 2u && div != 4u && div != 8u) return HAL_ERROR;
  if (Flash_Busy()) { clockWhileBusy++; return HAL_BUSY; }   /* app.c 가 idle 을 확인하고 불러야 함 → 0 이어야 정상 */
  FlashOp();
  spiDiv = div;
  return HAL_OK;
}

/* ---------- Python 에서 부르는 함수 ---------- */
int sim_init(uint32_t page_us, uint32_t erase_us, uint32_t min_div)
{
  pageUs = page_us;
  eraseUs = erase_us;
  minDiv = (uint8_t)min_div;
  memset(mem, 0xA5, sizeof mem);   /* 지우지 않고 쓰면 AND 결과가 틀려서 드러나게 */
  chipKnown = 1;
  return Link_Start(&huart, Wake) == HAL_OK ? 0 : -1;
}

/* PC → MCU 바이트 n 개 도착: circular DMA 에 쓰고 HT/TC 마다, 끝에 IDLE 이벤트 */
void sim_rx(const uint8_t *p, int n)
{
  if (!rxOn) return;
  while (n-- > 0) {
    rxBuf[rxPos++] = *p++;
    if (rxPos == rxSize / 2u) Link_RxEvent(&huart, rxPos);                    /* HT */
    else if (rxPos == rxSize) { Link_RxEvent(&huart, rxSize); rxPos = 0; }   /* TC */
  }
  Link_RxEvent(&huart, rxPos ? rxPos : rxSize);                               /* IDLE (TC 직후면 Size = 512) */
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
  if (txPending && !txHold) {
    memcpy(out, txPtr, txN);
    n = txN;
    txPending = 0;
    Link_TxCplt(&huart);
  }
  *did = d || n || gEvent;
  return n;
}

const uint8_t *sim_mem(void) { return mem; }
uint32_t sim_baud(void) { return lineBaud; }
/* 0 쓰기 횟수, 1 지우기 횟수, 2 잘못된 주소 쓰기, 3 바쁠 때 SPI 클럭 변경 시도, 4 정렬 안 된 CRC 버퍼,
 * 5 페이지 쓰기 결과를 보기 전에 시작한 플래시 작업 */
uint32_t sim_stat(int which)
{
  switch (which) {
  case 0: return writes;
  case 1: return erases;
  case 2: return badWrites;
  case 3: return clockWhileBusy;
  case 5: return opBeforeCheck;
  default: return crcMisaligned;
  }
}
uint32_t sim_spi_div(void) { return spiDiv; }
void sim_poke(uint32_t addr, uint8_t v) { mem[addr] = v; }   /* 테스트: 플래시 1 B 변조 */
uint32_t sim_crc_word(uint32_t w) { CRC_HandleTypeDef h = { 0xFFFFFFFFu }; return HAL_CRC_Accumulate(&h, &w, 1); }
int sim_flash_busy(void) { return Flash_Busy(); }
void sim_chip(int known) { chipKnown = (uint8_t)known; }   /* 0 = JEDEC ID 가 표에 없는 칩 (Flash_Chip() == NULL) */
void sim_load(uint32_t addr, const uint8_t *p, uint32_t n) { memcpy(mem + addr, p, n); }   /* 테스트: 플래시에 바로 씀 (업로드 없이) */
void sim_fast_read(int on) { fastRead = (uint8_t)on; }       /* 읽기를 0 µs 로 (4 MiB CRC 같은 긴 읽기를 빨리) */
void sim_flash_done(void) { busyUntil = 0; }                   /* 진행 중인 플래시 작업이 지금 끝남 */
void sim_write_err(int mode) { writeErr = (uint8_t)mode; }     /* 0 정상, 1 쓰기가 끝나면 오류, 2 Flash_WritePage 가 바로 HAL_ERROR */
void sim_read_err_at(uint32_t n) { readErrAt = n; }            /* 지금부터 n 번째 Flash_Read 가 오류로 끝남 (0 = 끔) */
void sim_tx_hold(int on) { txHold = (uint8_t)on; }             /* 1: TX DMA 가 끝나지 않음 (회선이 느림) → TX 버퍼 두 개가 다 참 */
void sim_rx_fail(uint32_t n) { rxFail = n; }                   /* 다음 n 번 RX DMA 시작 실패 */
/* UART 오류(ORE/FE/NE, 또는 TX DMA 오류)로 HAL 이 RX DMA 를 멈추고 HAL_UART_ErrorCallback 을 부름 */
void sim_uart_error(void)
{
  rxOn = 0;
  huart.RxState = HAL_UART_STATE_READY;
  Link_Error(&huart);
}
