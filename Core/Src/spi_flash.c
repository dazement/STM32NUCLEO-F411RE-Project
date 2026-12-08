/* SPI NOR 플래시 - spi_flash.h 참고 */
#include <stddef.h>
#include "spi_flash.h"

/* 칩 표. BUSY 핀이 없어 상태 레지스터(WIP)를 읽어야 하므로, 첫 확인을 typ 에 두어 읽는 횟수를 줄이고,
 * max 를 넘겨도 WIP 가 남아 있으면 칩 없음/고장으로 보고 실패한다. 칩을 더하려면 한 줄 추가 */
static const FlashChip chips[] = {
  /* W25Q32JV: 4 MiB, 64 KB 블록 지우기 D8h. tPP typ 0.4 / max 3 ms, tBE2 typ 150 ms / max 2 s
   * → WIP 확인 PP 1 + 26 번(100 µs 간격), BE 1 + 370 번(5 ms 간격) */
  { {0xEF, 0x40, 0x16}, 0x400000u, 256u, 0x10000u, 0xD8u, 400u, 3000u, 100u, 150000u, 2000000u, 5000u },
};

enum { S_IDLE, S_RD, S_WREN_BE, S_WEL_BE, S_BE, S_WREN_PP, S_WEL_PP, S_PP, S_WAIT, S_RDSR };

static SPI_HandleTypeDef *hs;
static TIM_HandleTypeDef *ht;
static GPIO_TypeDef *csPort;
static uint16_t csPin;
static void (*notify)(void);
static const FlashChip *volatile chip;
static uint8_t bootId[4];
static uint8_t *idBuf;                      /* 읽고 있는 JEDEC ID 버퍼: 끝나면 chip 을 다시 정함 */

static volatile uint8_t st, err;
static uint8_t cmd[4];                      /* IT 전송은 함수가 돌아온 뒤에도 읽으므로 static */
static const uint8_t rdsr[2] = {0x05, 0x00};
static uint8_t sr[2];
static uint8_t *pg;
static uint32_t pgAddr;
static uint8_t afterWip;
static uint16_t everyTicks, polls, maxPolls;

static void Cs(GPIO_PinState s) { HAL_GPIO_WritePin(csPort, csPin, s); }
static void Notify(void) { if (notify) notify(); }

static void Put3(uint8_t *p, uint32_t a)
{
  p[0] = (uint8_t)(a >> 16);
  p[1] = (uint8_t)(a >> 8);
  p[2] = (uint8_t)a;
}

static void Fail(void)
{
  Cs(GPIO_PIN_SET);
  HAL_TIM_Base_Stop_IT(ht);
  err = 1;
  idBuf = NULL;
  st = S_IDLE;
  Notify();
}

static void Done(void)
{
  st = S_IDLE;
  Notify();
}

static void Tx(uint8_t next, uint8_t *p, uint16_t n)
{
  HAL_StatusTypeDef r;

  st = next;
  Cs(GPIO_PIN_RESET);
  /* 1~4 B 명령은 IT, 260 B 페이지는 DMA */
  r = (n > sizeof cmd) ? HAL_SPI_Transmit_DMA(hs, p, n) : HAL_SPI_Transmit_IT(hs, p, n);
  if (r != HAL_OK) Fail();
}

/* WREN 뒤에 CS 를 한 번 올려야 WEL 이 선다 → TxCplt 에서 RDSR 로 WEL==1, WIP==0 확인 후 본 명령 송신 */
static void Wren(uint8_t next)
{
  cmd[0] = 0x06;
  Tx(next, cmd, 1);
}

static void ReadSr(uint8_t next)
{
  st = next;
  Cs(GPIO_PIN_RESET);
  if (HAL_SPI_TransmitReceive_IT(hs, rdsr, sr, 2) != HAL_OK) Fail();
}

static void Arm(uint16_t ticks)
{
  __HAL_TIM_SET_AUTORELOAD(ht, ticks - 1u);
  __HAL_TIM_SET_COUNTER(ht, 0);
  __HAL_TIM_CLEAR_FLAG(ht, TIM_FLAG_UPDATE);   /* Base_Init 이 남긴 UIF 를 안 지우면 시작하자마자 인터럽트 */
  if (HAL_TIM_Base_Start_IT(ht) != HAL_OK) Fail();
}

/* typ 에 첫 확인, 그 뒤 every 마다. 첫 확인 + polls × every >= max 가 되는 횟수까지 (값 범위는 Match 가 확인) */
static void WaitWip(uint8_t after, uint32_t typUs, uint32_t everyUs, uint32_t maxUs)
{
  st = S_WAIT;
  afterWip = after;
  everyTicks = (uint16_t)(everyUs / FLASH_TICK_US);
  maxPolls = (uint16_t)((maxUs - typUs + everyUs - 1u) / everyUs);
  polls = 0;
  Arm((uint16_t)(typUs / FLASH_TICK_US));
}

/* 1 ~ 0xFFFF 틱 (16 비트 ARR) 이면 그 값, 아니면 0 */
static uint16_t Ticks(uint32_t us) { return (us / FLASH_TICK_US - 1u <= 0xFFFEu) ? (uint16_t)(us / FLASH_TICK_US) : 0u; }
static uint8_t Waits(uint32_t typ, uint32_t max, uint32_t every)
{
  return Ticks(typ) && Ticks(every) && typ <= max && (max - typ + every - 1u) / every <= 0xFFFFu;
}

/* 표에서 ID 가 같고 이 드라이버가 다룰 수 있는 칩: 버퍼 = FLASH_PAGE, 블록 정렬 검사가 & 로 됨, 블록 정렬 시작 + 크기 <= size
 * 이면 지워지는 범위도 칩 안 (size 가 block 의 배수), 대기 시간이 16 비트 타이머에 들어감 */
static const FlashChip *Match(const uint8_t *id)
{
  const FlashChip *c;

  for (c = chips; c < chips + sizeof chips / sizeof chips[0]; c++) {
    if (c->id[0] != id[0] || c->id[1] != id[1] || c->id[2] != id[2]) continue;
    if (c->page != FLASH_PAGE || c->block < c->page || (c->block & (c->block - 1u)) || c->size % c->block
        || !Waits(c->pageTypUs, c->pageMaxUs, c->pagePollUs) || !Waits(c->eraseTypUs, c->eraseMaxUs, c->erasePollUs)) return NULL;
    return c;
  }
  return NULL;
}

HAL_StatusTypeDef Flash_Init(SPI_HandleTypeDef *hspi, TIM_HandleTypeDef *htim,
                             GPIO_TypeDef *port, uint16_t pin, void (*done)(void))
{
  hs = hspi;
  ht = htim;
  csPort = port;
  csPin = pin;
  notify = done;
  chip = NULL;
  Cs(GPIO_PIN_SET);
  return Flash_ReadID(bootId);
}

const FlashChip *Flash_Chip(void) { return chip; }

uint8_t Flash_Busy(void)  { return st != S_IDLE; }
uint8_t Flash_Error(void) { return err; }

static HAL_StatusTypeDef Rd(uint8_t c, uint32_t addr, uint8_t *buf, uint16_t n)
{
  if (st != S_IDLE) return HAL_BUSY;
  err = 0;
  buf[0] = c;
  Put3(buf + 1, addr);
  st = S_RD;
  idBuf = (c == 0x9Fu) ? buf : NULL;
  Cs(GPIO_PIN_RESET);
  /* TX 와 RX 가 같은 버퍼: TX DMA 가 항상 RX 보다 앞서므로 안전 (HAL_SPI_Receive_DMA 도 같은 방식) */
  if (HAL_SPI_TransmitReceive_DMA(hs, buf, buf, n) != HAL_OK) { Fail(); return HAL_ERROR; }
  return HAL_OK;
}

HAL_StatusTypeDef Flash_ReadID(uint8_t *buf) { return Rd(0x9F, 0, buf, 4); }

HAL_StatusTypeDef Flash_Read(uint32_t addr, uint8_t *buf, uint16_t len)
{
  if (!chip) return HAL_ERROR;
  return Rd(0x03, addr, buf, (uint16_t)(FLASH_HDR + len));
}

HAL_StatusTypeDef Flash_WritePage(uint32_t addr, uint8_t *buf)
{
  if (!chip) return HAL_ERROR;
  if (st != S_IDLE) return HAL_BUSY;
  err = 0;
  pg = buf;
  pgAddr = addr;
  Wren((addr & (chip->block - 1u)) == 0u ? S_WREN_BE : S_WREN_PP);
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
  hs->Init.BaudRatePrescaler = p;
  return HAL_SPI_Init(hs);                  /* 상태가 READY 라 MspInit 없이 CR1 만 다시 씀 */
}

/* TIM3, SPI2, DMA1 S3/S4 는 모두 preemption 2 → 서로 끼어들지 않으므로 아래 상태 전이는 원자적 */

void Flash_TimElapsed(TIM_HandleTypeDef *htim)
{
  if (htim != ht || st != S_WAIT) return;
  HAL_TIM_Base_Stop_IT(ht);
  ReadSr(S_RDSR);
}

void Flash_SpiTxCplt(SPI_HandleTypeDef *hspi)
{
  if (hspi != hs) return;
  Cs(GPIO_PIN_SET);   /* HAL 이 BSY 해제까지 확인한 뒤 부르므로 마지막 비트까지 나간 상태 */
  switch (st) {
  case S_WREN_BE: ReadSr(S_WEL_BE); break;
  case S_BE:      WaitWip(S_WREN_PP, chip->eraseTypUs, chip->erasePollUs, chip->eraseMaxUs); break;
  case S_WREN_PP: ReadSr(S_WEL_PP); break;
  case S_PP:      WaitWip(S_IDLE, chip->pageTypUs, chip->pagePollUs, chip->pageMaxUs); break;
  default:        Fail(); break;
  }
}

void Flash_SpiTxRxCplt(SPI_HandleTypeDef *hspi)
{
  if (hspi != hs) return;
  Cs(GPIO_PIN_SET);
  if (st == S_RD) {                                     /* 읽기 끝 */
    if (idBuf) { chip = Match(idBuf + 1); idBuf = NULL; }   /* ID 를 읽었으면 칩을 다시 정함 (배선이 나중에 붙어도) */
    Done();
    return;
  }
  if (st == S_WEL_BE || st == S_WEL_PP) {               /* WREN 직후 WEL==1, WIP==0 확인 (쓰기 보호·배선 이상 조기 감지) */
    if ((sr[1] & 0x03u) != 0x02u) { Fail(); return; }
    if (st == S_WEL_BE) { cmd[0] = chip->eraseCmd; Put3(cmd + 1, pgAddr); Tx(S_BE, cmd, 4); }
    else { pg[0] = 0x02; Put3(pg + 1, pgAddr); Tx(S_PP, pg, FLASH_HDR + FLASH_PAGE); }
    return;
  }
  if (st != S_RDSR) { Fail(); return; }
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

void Flash_SpiError(SPI_HandleTypeDef *hspi)
{
  if (hspi == hs) Fail();
}
