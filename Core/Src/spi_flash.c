#include "spi_flash.h"
#include "main.h"

extern SPI_HandleTypeDef hspi2;
extern TIM_HandleTypeDef htim3;

/* W25Q32JV 데이터시트: tPP(페이지 쓰기) typ 0.4 / max 3 ms, tBE2(64 KB 블록 지우기) typ 150 ms / max 2 s.
 * BUSY 핀이 없어 상태 레지스터(WIP)를 읽어야 하므로, 첫 확인을 typ 에 두어 읽는 횟수를 줄이고,
 * max 를 넘겨도 WIP 가 남아 있으면 칩 없음/고장으로 보고 실패한다.
 * TIM3: 100 MHz / (999 + 1) = 10 µs 틱, 16비트 → 한 번에 최대 655 ms */
#define TICK_US   10u
#define TICKS(us) ((us) / TICK_US)
#define PP_TYP_US 400u
#define PP_MAX_US 3000u
#define PP_EVERY_US 100u
#define BE_TYP_US 150000u
#define BE_MAX_US 2000000u
#define BE_EVERY_US 5000u
/* 첫 확인 + polls × 간격 >= max 가 되는 횟수: PP 26 번(3.0 ms), BE 370 번(2.0 s) */
#define PP_POLLS  ((PP_MAX_US - PP_TYP_US + PP_EVERY_US - 1u) / PP_EVERY_US)
#define BE_POLLS  ((BE_MAX_US - BE_TYP_US + BE_EVERY_US - 1u) / BE_EVERY_US)
_Static_assert(TICKS(BE_TYP_US) <= 0xFFFFu && TICKS(BE_EVERY_US) <= 0xFFFFu, "TIM3 16-bit ARR");
_Static_assert(TICKS(PP_EVERY_US) >= 1u, "tick too coarse");
_Static_assert(FLASH_BYTES % FLASH_BLOCK == 0u, "block-aligned start + size <= FLASH_BYTES keeps the erased range in flash");

enum { S_IDLE, S_RD, S_WREN_BE, S_BE, S_WREN_PP, S_PP, S_WAIT, S_RDSR };

static volatile uint8_t st, err;
static uint8_t cmd[4];                      /* IT 전송은 함수가 돌아온 뒤에도 읽으므로 static */
static const uint8_t rdsr[2] = {0x05, 0x00};
static uint8_t sr[2];
static uint8_t *pg;
static uint32_t pgAddr;
static uint8_t afterWip;
static uint16_t everyTicks, polls, maxPolls;

static void Cs(GPIO_PinState s) { HAL_GPIO_WritePin(SPI2_CS_GPIO_Port, SPI2_CS_Pin, s); }

static void Put3(uint8_t *p, uint32_t a)
{
  p[0] = (uint8_t)(a >> 16);
  p[1] = (uint8_t)(a >> 8);
  p[2] = (uint8_t)a;
}

static void Fail(void)
{
  Cs(GPIO_PIN_SET);
  HAL_TIM_Base_Stop_IT(&htim3);
  err = 1;
  st = S_IDLE;
  gEvent = 1;
}

static void Done(void)
{
  st = S_IDLE;
  gEvent = 1;
}

static void Tx(uint8_t next, uint8_t *p, uint16_t n)
{
  HAL_StatusTypeDef r;

  st = next;
  Cs(GPIO_PIN_RESET);
  /* 1~4 B 명령은 IT, 260 B 페이지는 DMA */
  r = (n > sizeof cmd) ? HAL_SPI_Transmit_DMA(&hspi2, p, n) : HAL_SPI_Transmit_IT(&hspi2, p, n);
  if (r != HAL_OK) Fail();
}

/* WREN 뒤에 CS 를 한 번 올려야 WEL 이 선다 → 다음 명령은 TxCplt 에서 따로 보낸다 */
static void Wren(uint8_t next)
{
  cmd[0] = 0x06;
  Tx(next, cmd, 1);
}

static void Arm(uint16_t ticks)
{
  __HAL_TIM_SET_AUTORELOAD(&htim3, ticks - 1u);
  __HAL_TIM_SET_COUNTER(&htim3, 0);
  __HAL_TIM_CLEAR_FLAG(&htim3, TIM_FLAG_UPDATE);   /* Base_Init 이 남긴 UIF 를 안 지우면 시작하자마자 인터럽트 */
  if (HAL_TIM_Base_Start_IT(&htim3) != HAL_OK) Fail();
}

static void WaitWip(uint8_t after, uint16_t firstTicks, uint16_t every, uint16_t limit)
{
  st = S_WAIT;
  afterWip = after;
  everyTicks = every;
  maxPolls = limit;
  polls = 0;
  Arm(firstTicks);
}

uint8_t Flash_Busy(void)  { return st != S_IDLE; }
uint8_t Flash_Error(void) { return err; }

static HAL_StatusTypeDef Rd(uint8_t c, uint32_t addr, uint8_t *buf, uint16_t n)
{
  if (st != S_IDLE) return HAL_BUSY;
  err = 0;
  buf[0] = c;
  Put3(buf + 1, addr);
  st = S_RD;
  Cs(GPIO_PIN_RESET);
  /* TX 와 RX 가 같은 버퍼: TX DMA 가 항상 RX 보다 앞서므로 안전 (HAL_SPI_Receive_DMA 도 같은 방식) */
  if (HAL_SPI_TransmitReceive_DMA(&hspi2, buf, buf, n) != HAL_OK) { Fail(); return HAL_ERROR; }
  return HAL_OK;
}

HAL_StatusTypeDef Flash_ReadID(uint8_t *buf) { return Rd(0x9F, 0, buf, 4); }

HAL_StatusTypeDef Flash_Read(uint32_t addr, uint8_t *buf, uint16_t len)
{
  return Rd(0x03, addr, buf, (uint16_t)(FLASH_HDR + len));
}

HAL_StatusTypeDef Flash_WritePage(uint32_t addr, uint8_t *buf)
{
  if (st != S_IDLE) return HAL_BUSY;
  err = 0;
  pg = buf;
  pgAddr = addr;
  Wren((addr & (FLASH_BLOCK - 1u)) == 0u ? S_WREN_BE : S_WREN_PP);
  return err ? HAL_ERROR : HAL_OK;
}

HAL_StatusTypeDef Flash_SetClockDiv(uint8_t div)
{
  uint32_t p;

  switch (div) {
  case 2u: p = SPI_BAUDRATEPRESCALER_2; break;
  case 4u: p = SPI_BAUDRATEPRESCALER_4; break;
  case 8u: p = SPI_BAUDRATEPRESCALER_8; break;
  default: return HAL_ERROR;
  }
  if (st != S_IDLE) return HAL_BUSY;        /* 전송/WIP 대기 중엔 SPI 를 건드리지 않는다 */
  hspi2.Init.BaudRatePrescaler = p;
  return HAL_SPI_Init(&hspi2);              /* 상태가 READY 라 MspInit 없이 CR1 만 다시 씀 */
}

/* TIM3, SPI2, DMA1 S3/S4 는 모두 preemption 2 → 서로 끼어들지 않으므로 아래 상태 전이는 원자적 */

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim != &htim3 || st != S_WAIT) return;
  HAL_TIM_Base_Stop_IT(&htim3);
  st = S_RDSR;
  Cs(GPIO_PIN_RESET);
  if (HAL_SPI_TransmitReceive_IT(&hspi2, rdsr, sr, 2) != HAL_OK) Fail();
}

void HAL_SPI_TxCpltCallback(SPI_HandleTypeDef *hspi)
{
  if (hspi != &hspi2) return;
  Cs(GPIO_PIN_SET);   /* HAL 이 BSY 해제까지 확인한 뒤 부르므로 마지막 비트까지 나간 상태 */
  switch (st) {
  case S_WREN_BE: cmd[0] = 0xD8; Put3(cmd + 1, pgAddr); Tx(S_BE, cmd, 4); break;
  case S_BE:      WaitWip(S_WREN_PP, TICKS(BE_TYP_US), TICKS(BE_EVERY_US), BE_POLLS); break;
  case S_WREN_PP: pg[0] = 0x02; Put3(pg + 1, pgAddr); Tx(S_PP, pg, FLASH_HDR + FLASH_PAGE); break;
  case S_PP:      WaitWip(S_IDLE, TICKS(PP_TYP_US), TICKS(PP_EVERY_US), PP_POLLS); break;
  default:        Fail(); break;
  }
}

void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi)
{
  if (hspi != &hspi2) return;
  Cs(GPIO_PIN_SET);
  if (st != S_RDSR) { Done(); return; }                  /* S_RD: 읽기 끝 */
  if (sr[1] & 0x01u) {                                  /* WIP = 아직 쓰는/지우는 중 */
    if (++polls > maxPolls) { Fail(); return; }         /* 데이터시트 max 를 넘김 */
    st = S_WAIT;
    Arm(everyTicks);
  } else if (afterWip == S_WREN_PP) {
    Wren(S_WREN_PP);                                    /* 블록 지우기 끝 → 페이지 쓰기 */
  } else {
    Done();
  }
}

void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *hspi)
{
  if (hspi == &hspi2) Fail();
}
