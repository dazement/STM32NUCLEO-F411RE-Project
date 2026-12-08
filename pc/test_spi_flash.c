/* Core/Src/spi_flash.c 호스트 테스트: SPI/TIM/GPIO HAL 대역을 두고 명령 순서, WIP 대기 시간, 실패 판정, 칩 확인을 본다.
 *   cc -Wall -Wextra -Werror -Isim -I../Core/Inc test_spi_flash.c ../Core/Src/spi_flash.c -o /tmp/tf && /tmp/tf   (pc 폴더에서)
 * 전송은 시작만 기록하고, 테스트가 Finish() 로 끝내면 main.c 처럼 Flash_Spi* 를 부른다 */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "spi_flash.h"

static SPI_HandleTypeDef hspi, otherSpi;
static TIM_HandleTypeDef htim, otherTim;
static GPIO_TypeDef port;
static int cs = 1, timOn, notified;

/* 진행 중인 전송 하나 */
enum { NONE, TX, TXRX };
static int kind;
static const uint8_t *txp;
static uint8_t *rxp;
static uint16_t len;

void HAL_GPIO_WritePin(GPIO_TypeDef *p, uint16_t pin, GPIO_PinState s) { assert(p == &port && pin == 0x40u); cs = s; }
HAL_StatusTypeDef HAL_SPI_Init(SPI_HandleTypeDef *h) { assert(h == &hspi); return HAL_OK; }
static HAL_StatusTypeDef Start(SPI_HandleTypeDef *h, int k, const uint8_t *t, uint8_t *r, uint16_t n)
{
  assert(h == &hspi && kind == NONE && cs == 0);
  kind = k; txp = t; rxp = r; len = n;
  return HAL_OK;
}
HAL_StatusTypeDef HAL_SPI_Transmit_IT(SPI_HandleTypeDef *h, const uint8_t *p, uint16_t n) { assert(n <= 4u); return Start(h, TX, p, NULL, n); }
HAL_StatusTypeDef HAL_SPI_Transmit_DMA(SPI_HandleTypeDef *h, const uint8_t *p, uint16_t n) { assert(n > 4u); return Start(h, TX, p, NULL, n); }
HAL_StatusTypeDef HAL_SPI_TransmitReceive_IT(SPI_HandleTypeDef *h, const uint8_t *t, uint8_t *r, uint16_t n) { return Start(h, TXRX, t, r, n); }
HAL_StatusTypeDef HAL_SPI_TransmitReceive_DMA(SPI_HandleTypeDef *h, const uint8_t *t, uint8_t *r, uint16_t n) { return Start(h, TXRX, t, r, n); }
HAL_StatusTypeDef HAL_TIM_Base_Start_IT(TIM_HandleTypeDef *h) { assert(h == &htim && !timOn && kind == NONE && cs == 1); timOn = 1; return HAL_OK; }
HAL_StatusTypeDef HAL_TIM_Base_Stop_IT(TIM_HandleTypeDef *h) { assert(h == &htim); timOn = 0; return HAL_OK; }

static void Wake(void) { notified++; }

/* 지금 전송의 종류, 길이, 앞 바이트 확인 */
static void Expect(int k, uint16_t n, const uint8_t *head, uint16_t hn)
{
  assert(kind == k && len == n && memcmp(txp, head, hn) == 0);
}

/* 전송 끝: 받는 쪽이면 MISO 바이트(rx[1..])를 채우고 완료 콜백. 남의 핸들은 무시해야 함 */
static void Finish(const uint8_t *miso, uint16_t mn)
{
  int k = kind;

  if (k == TXRX && miso) memcpy(rxp + 1, miso, mn);
  kind = NONE;
  Flash_SpiTxCplt(&otherSpi);
  Flash_SpiTxRxCplt(&otherSpi);
  if (k == TX) Flash_SpiTxCplt(&hspi); else Flash_SpiTxRxCplt(&hspi);
}

/* 타이머가 돌고 있고 ARR + 1 = ticks 인지 본 뒤 만료 */
static void Elapse(uint32_t ticks)
{
  assert(timOn && htim.arr + 1u == ticks && kind == NONE);
  Flash_TimElapsed(&otherTim);
  assert(timOn);
  Flash_TimElapsed(&htim);
}

static const uint8_t W25Q32[3] = {0xEF, 0x40, 0x16};

static void ReadId(const uint8_t *id)
{
  static uint8_t buf[4];
  assert(Flash_ReadID(buf) == HAL_OK);
  Expect(TXRX, 4, (const uint8_t[]){0x9F}, 1);
  Finish(id, 3);
  assert(!Flash_Busy() && !Flash_Error() && memcmp(buf + 1, id, 3) == 0);
}

/* WIP 를 wipPolls 번 1 로 보여 준 뒤 0. 첫 확인 typ / 그 뒤 every 틱 확인. 읽은 상태 레지스터 횟수 반환 */
static int Wip(uint32_t typTicks, uint32_t everyTicks, int wipPolls, int fail)
{
  int i;
  static const uint8_t busy = 0x01, idle = 0x00;

  for (i = 0; ; i++) {
    Elapse(i == 0 ? typTicks : everyTicks);
    Expect(TXRX, 2, (const uint8_t[]){0x05}, 1);
    if (i < wipPolls) Finish(&busy, 1); else { Finish(&idle, 1); return i + 1; }
    if (Flash_Error()) { assert(fail && !Flash_Busy() && !timOn && cs == 1); return i + 1; }
  }
}

static uint8_t page[FLASH_HDR + FLASH_PAGE];

#define SR_WEL 0x02u   /* WREN 직후 정상 상태 레지스터: WEL = 1, WIP = 0 */

/* WREN(06) 을 보내고, 이어서 RDSR(05) 로 WEL/WIP 를 읽는다. sr = 칩이 돌려주는 상태 레지스터 */
static void Wren(uint8_t sr)
{
  Expect(TX, 1, (const uint8_t[]){0x06}, 1); Finish(NULL, 0);
  assert(Flash_Busy() && cs == 0 && !timOn);
  Expect(TXRX, 2, (const uint8_t[]){0x05}, 1); Finish(&sr, 1);
}

static void WritePage(uint32_t addr, int block, int eraseWip, int pageWip)
{
  uint8_t a[3] = {(uint8_t)(addr >> 16), (uint8_t)(addr >> 8), (uint8_t)addr};

  notified = 0;
  assert(Flash_WritePage(addr, page) == HAL_OK && Flash_Busy());
  assert(Flash_Read(0, page, 1) == HAL_BUSY);
  Wren(SR_WEL);
  if (block) {
    Expect(TX, 4, (const uint8_t[]){0xD8, a[0], a[1], a[2]}, 4); Finish(NULL, 0);
    assert(Wip(15000, 500, eraseWip, 0) == eraseWip + 1);      /* 150 ms, 5 ms 간격 (10 µs 틱) */
    Wren(SR_WEL);
  }
  Expect(TX, FLASH_HDR + FLASH_PAGE, (const uint8_t[]){0x02, a[0], a[1], a[2]}, 4); Finish(NULL, 0);
  assert(Wip(40, 10, pageWip, 0) == pageWip + 1);              /* 0.4 ms, 100 µs 간격 */
  assert(!Flash_Busy() && !Flash_Error() && cs == 1 && notified == 1);
}

/* WREN 뒤 상태 레지스터가 WEL = 1, WIP = 0 이 아니면 지우기(D8)/페이지 쓰기(02)를 보내지 않고 바로 실패.
 * 0x00 = WEL 이 안 섬(쓰기 보호, WP#, MOSI 끊김), 0xFF = MISO 가 1 로 떠 있음(배선 빠짐), 0x03/0x01 = 아직 바쁨.
 * afterErase: 블록 지우기는 성공하고 그 뒤 페이지 쓰기 앞 WREN 확인에서 실패 */
static void WelFail(uint32_t addr, int afterErase, uint8_t sr)
{
  notified = 0;
  assert(Flash_WritePage(addr, page) == HAL_OK && Flash_Busy());
  if (afterErase) {
    Wren(SR_WEL);
    Expect(TX, 4, (const uint8_t[]){0xD8}, 1); Finish(NULL, 0);
    assert(Wip(15000, 500, 0, 0) == 1);
    assert(notified == 0);
  }
  Wren(sr);
  assert(Flash_Error() && !Flash_Busy() && kind == NONE && cs == 1 && !timOn && notified == 1);
}

int main(void)
{
  static uint8_t buf[FLASH_HDR + 16];
  int n;

  /* 부팅: Init 이 JEDEC ID 읽기를 시작. 끝나면 칩이 정해짐 */
  assert(Flash_Init(&hspi, &htim, &port, 0x40u, Wake) == HAL_OK && Flash_Busy() && Flash_Chip() == NULL);
  Expect(TXRX, 4, (const uint8_t[]){0x9F}, 1);
  Finish(W25Q32, 3);
  assert(!Flash_Busy() && notified == 1 && cs == 1);
  assert(Flash_Chip() && Flash_Chip()->size == 0x400000u && Flash_Chip()->block == 0x10000u && Flash_Chip()->eraseCmd == 0xD8u);

  /* 읽기: 03 + 주소 3 B */
  assert(Flash_Read(0x123456u, buf, 16) == HAL_OK);
  Expect(TXRX, FLASH_HDR + 16, (const uint8_t[]){0x03, 0x12, 0x34, 0x56}, 4);
  Finish(NULL, 0);
  assert(!Flash_Busy() && !Flash_Error());

  /* 블록 첫 페이지: 06, D8 지우기, WIP 대기, 06, 02 페이지 쓰기, WIP 대기. 블록 중간 페이지는 지우기 없음 */
  WritePage(0x010000u, 1, 3, 2);
  WritePage(0x010100u, 0, 0, 0);
  WritePage(0x011000u, 0, 0, 0);                              /* 4 KB 경계지만 블록 중간: 지우지 않음 */
  WritePage(0x3F0000u, 1, 0, 1);

  /* 데이터시트 max 를 넘기면 실패: 페이지 3 ms = 첫 확인 0.4 ms + 26 × 0.1 ms, 블록 2 s = 150 ms + 370 × 5 ms (이전 PP_POLLS / BE_POLLS 와 같음) */
  assert(Flash_WritePage(0x010200u, page) == HAL_OK);
  Wren(SR_WEL); Finish(NULL, 0);
  n = Wip(40, 10, 1000, 1);
  assert(n == 1 + 26 && Flash_Error());
  assert(Flash_WritePage(0x020000u, page) == HAL_OK && !Flash_Error());
  Wren(SR_WEL); Finish(NULL, 0);
  n = Wip(15000, 500, 1000, 1);
  assert(n == 1 + 370 && Flash_Error());

  /* WREN 확인 실패: 블록 첫 페이지(지우기 앞), 블록 중간(페이지 쓰기 앞), 지우기 뒤 페이지 쓰기 앞. 실패 뒤 다음 쓰기는 정상 */
  {
    static const uint8_t bad[] = {0x00, 0xFF, 0x03, 0x01};
    unsigned i;
    for (i = 0; i < sizeof bad; i++) {
      WelFail(0x030000u, 0, bad[i]);
      WelFail(0x030100u, 0, bad[i]);
      WelFail(0x040000u, 1, bad[i]);
    }
  }
  WritePage(0x030000u, 1, 0, 0);
  WritePage(0x030100u, 0, 0, 0);

  /* SPI 클럭: 2/4/8 만, idle 일 때만 */
  assert(Flash_SetClockDiv(4) == HAL_OK && hspi.Init.BaudRatePrescaler == SPI_BAUDRATEPRESCALER_4);
  assert(Flash_SetClockDiv(3) == HAL_ERROR && hspi.Init.BaudRatePrescaler == SPI_BAUDRATEPRESCALER_4);
  assert(Flash_Read(0, buf, 1) == HAL_OK && Flash_SetClockDiv(2) == HAL_BUSY);
  Finish(NULL, 0);

  /* 표에 없는 ID: 읽기/쓰기 HAL_ERROR, ID 읽기와 클럭 변경은 됨. 다시 W25Q32 를 읽으면 복구 */
  ReadId((const uint8_t[]){0xEF, 0x40, 0x17});
  assert(Flash_Chip() == NULL);
  assert(Flash_Read(0, buf, 1) == HAL_ERROR && Flash_WritePage(0, page) == HAL_ERROR && !Flash_Busy());
  assert(Flash_SetClockDiv(8) == HAL_OK && hspi.Init.BaudRatePrescaler == SPI_BAUDRATEPRESCALER_8);
  ReadId((const uint8_t[]){0xC8, 0x40, 0x16});                /* 제조사만 다름 (GD25Q32): 표에 없음 */
  assert(Flash_Chip() == NULL);
  ReadId((const uint8_t[]){0xEF, 0x41, 0x16});                /* 메모리 타입만 다름 */
  assert(Flash_Chip() == NULL);
  ReadId((const uint8_t[]){0xFF, 0xFF, 0xFF});                /* MISO 가 떠 있음 (배선 빠짐) */
  assert(Flash_Chip() == NULL);
  ReadId(W25Q32);
  assert(Flash_Chip() != NULL);
  WritePage(0x000000u, 1, 0, 0);

  printf("spi_flash OK\n");
  return 0;
}
