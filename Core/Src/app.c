/* 응용 계층 - app.h 참고 */
#include <string.h>
#include "app.h"
#include "uart_link.h"
#include "spi_flash.h"
#include "bmp_gray.h"

#define ROW_MAX    6144u       /* shortcut: 24-bit 한 행 6144 B(폭 2048 px)까지만. 더 넓은 이미지는 행을 나눠 읽도록 바꿀 것 */
#define GQ_SIZE    8192u       /* 2의 거듭제곱: 회색 헤더 1078 B + 행 여러 개 */
#define AUX_MAX    256u        /* 헤더 뒤 ~ 픽셀 시작(gap), 픽셀 끝 ~ 파일 끝(tail) 을 CRC 용으로 읽는 조각 크기 */

extern CRC_HandleTypeDef hcrc;
#define PAGE_RING  16u         /* 2의 거듭제곱: 받은 페이지를 플래시에 쓰기 전까지 담는 링 (블록 지우는 동안 PC 윈도우를 받아 둠) */

/* linger: 업로드가 끝난 뒤에도 마지막 번호(pre)를 기억. 마지막 ACK 가 사라져 PC 가 마지막 프레임을 다시 보내면 ACK 만 다시 */
static struct { uint8_t active, finishing, linger, pre; uint32_t addr, left; } dl;
static uint8_t page[PAGE_RING][FLASH_HDR + FLASH_PAGE];
static uint32_t pageAddr[PAGE_RING];
static uint8_t pageFull[PAGE_RING], pageW, pageR, pageWriting;

enum { RB_IDLE, RB_HDR, RB_ROWS };
/* reading: 0 없음, 1 행, 2 aux 조각. pos = CRC 에 넣은 바이트 수(= 파일 오프셋), len4 = CRC 범위(4 의 배수) */
static struct { uint8_t state, reading; uint16_t idx; uint32_t base, size, next, conv, pos, len4, auxLen, crc; BmpInfo bi; } rb;
/* 행 버퍼: 파일 오프셋과 메모리 주소의 4 B 정렬을 맞추려고 (off & 3) 만큼 밀어서 읽는다 → 최대 +3.
 * 한 행 크기를 4 의 배수(+4)로 해야 row[1] 도 4 B 정렬에서 시작한다 (+3 이면 row[1] 이 어긋남) */
#define ROW_BUF (FLASH_HDR + ROW_MAX + 4u)
_Static_assert(ROW_BUF % 4u == 0u, "row[1] must stay 4-byte aligned");
static uint8_t row[2][ROW_BUF] __attribute__((aligned(4)));
static uint8_t aux[FLASH_HDR + AUX_MAX + 4u] __attribute__((aligned(4)));
static union { uint32_t w; uint8_t b[4]; } crcCarry;   /* 4 B 를 못 채운 앞/뒤 조각 (리틀엔디언 = 메모리 워드 그대로) */
static uint8_t rowState[2];   /* 0 비었음, 1 DMA 읽는 중, 2 변환 대기 */
static uint8_t gq[GQ_SIZE];
static uint32_t gqHead, gqTail;

static uint8_t idBuf[4], idPending;
static uint8_t nackPending, nackIdx;         /* TX 버퍼가 가득 찼을 때 에러 NACK 를 놓치지 않고 다음 폴에서 송신 */

/* 업로드 중인 PC 는 '0''8' 만 보낸다. 다른 명령이 왔다 = PC 가 업로드 도중 사라졌다가 새로 연결.
 * 시간 초과로는 업로드를 취소하지 않으므로 여기서 남은 업로드를 버린다 (쓰던 페이지는 DlStep 이 마무리) */
static void NewSession(void);

static void SendNack(uint8_t idx)
{
  if (Link_TxAlloc()) Link_Nack(idx);
  else { nackPending = 1; nackIdx = idx; }
}

static uint32_t Be32(const uint8_t *p)   /* 책의 FileSize 조립은 [9]<<16 오타가 있었음 */
{
  return (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3];
}

/* ---------- Ch0: JEDEC ID (배선 확인) ---------- */
static uint8_t Ch0Func(void)
{
  NewSession();
  if (rb.state || idPending) { Link_Nack('0'); return 1; }
  if (pageWriting || Flash_Busy()) return 0;
  if (Flash_ReadID(idBuf) != HAL_OK) Link_Nack('0');
  else idPending = 1;
  return 1;
}

static uint8_t IdStep(void)
{
  uint8_t *f;

  if (!idPending || Flash_Busy() || (f = Link_TxAlloc()) == NULL) return 0;
  idPending = 0;
  if (Flash_Error()) { Link_Nack('0'); return 1; }
  f[1] = '0';
  f[2] = '0';
  memcpy(f + 3, idBuf + 1, 3);
  Link_TxFrame(f, 5);
  return 1;
}

/* ---------- Ch8: PC → 플래시 다운로드 (책 Channel8Func) ---------- */
static void DlAbort(void)
{
  dl.active = dl.finishing = dl.linger = 0;
  memset(pageFull, 0, sizeof pageFull);   /* 쓰고 있던 페이지는 DlStep 이 끝까지 마무리 */
}

static void NewSession(void)
{
  if (dl.active) DlAbort();
}

/* 16 B 시작 프레임인가: STX '0''8' 0x20 0x31 0x00 Addr[4] Size[4] ETX CHK (앞 16 B 만 봄).
 * 업로드 중에도 PC 재시작/시작 ACK 유실 재전송을 알아보려고 ETX·CHK 까지 확인한다.
 * 데이터 프레임이 이것과 헷갈리려면 번호 0x20 + 데이터 앞 2 B + 11 번째 ETX + 체크섬까지 맞아야 함 (약 2^-40) */
static uint8_t IsStart(const uint8_t *f)
{
  return f[3] == 0x20u && f[4] == 0x31u && f[5] == 0u && Link_FrameAt(f, 16u);
}

/* linger 중 262 B 데이터 프레임으로 볼 것: 마지막 번호의 중복만 */
static uint8_t IsLastDup(const uint8_t *f)
{
  return dl.linger && f[3] == dl.pre && !IsStart(f);
}

static uint8_t Ch8Start(const uint8_t *f)
{
  uint32_t addr = Be32(f + 6), size = Be32(f + 10);
  const FlashChip *c = Flash_Chip();

  if (rb.state || idPending) { Link_Nack(f[5]); return 1; }
  if (pageWriting) return 0;   /* 취소된 쓰기가 끝날 때까지 프레임을 큐에 둔다 */
  /* 블록(W25Q32: 64 KB) 정렬. 블록 첫 페이지마다 그 블록 전체를 지우므로 지워지는 범위는 addr ~ (addr+size 를 블록 단위로 올림).
   * addr 이 블록 정렬이고 칩 크기가 블록의 배수라(spi_flash.c Match 가 확인) size <= c->size - addr 이면 그 범위도 플래시 안.
   * 모르는 칩(c == NULL)이면 NACK */
  if (!c || f[3] != 0x20u || f[4] != 0x31u || f[5] != 0u || (addr & (c->block - 1u)) || addr >= c->size || size == 0u || size > c->size - addr) {
    Link_Nack(f[5]);
    return 1;
  }
  dl.active = 1;
  dl.finishing = dl.linger = 0;
  dl.pre = 0;
  dl.addr = addr;
  dl.left = size;
  pageW = pageR = 0;
  Link_Ack(0);
  return 1;
}

static uint8_t Ch8Data(const uint8_t *f)
{
  uint8_t idx = f[3];

  if (idx == dl.pre) {                       /* ACK 가 늦거나 사라져 PC 가 재전송: 다시 쓰지 않고 ACK 만 */
    if (!dl.finishing) Link_Ack(idx);
    return 1;
  }
  /* Go-Back-N: 기다리는 번호(pre+1, 255 → 0 넘김 포함)가 아니면 조용히 버린다.
   * 앞 프레임이 빠져 건너뛴 것이든 재전송된 옛 프레임이든 PC 가 시간 초과 뒤 확인된 다음 번호부터 다시 보낸다 */
  if (idx != (uint8_t)(dl.pre + 1u)) return 1;
  if (pageFull[pageW]) return 0;             /* 링이 가득(블록 지우는 중): 큐에 두고 나중에 ACK */
  memcpy(page[pageW] + FLASH_HDR, f + 4, FLASH_PAGE);
  pageAddr[pageW] = dl.addr;
  pageFull[pageW] = 1;
  pageW = (pageW + 1u) & (PAGE_RING - 1u);
  dl.addr += FLASH_PAGE;
  dl.left -= (dl.left < FLASH_PAGE) ? dl.left : FLASH_PAGE;
  dl.pre = idx;
  if (dl.left == 0u) dl.finishing = 1;       /* 마지막 ACK 는 모든 페이지가 플래시에 들어간 뒤 */
  else Link_Ack(idx);                        /* 빈 페이지에 복사했으니 바로 ACK → 다음 프레임 수신과 쓰기가 겹친다 (ACK 는 누적: idx 까지 다 받음) */
  return 1;
}

static uint8_t DlStep(void)
{
  if (pageWriting) {
    if (Flash_Busy()) return 0;
    pageWriting = 0;
    pageFull[pageR] = 0;
    pageR = (pageR + 1u) & (PAGE_RING - 1u);
    if (Flash_Error() && dl.active) { uint8_t idx = dl.pre; DlAbort(); SendNack(idx); }
    return 1;
  }
  if (pageFull[pageR]) {
    if (Flash_Busy()) return 0;
    if (Flash_WritePage(pageAddr[pageR], page[pageR]) != HAL_OK) { uint8_t idx = dl.pre; DlAbort(); SendNack(idx); return 1; }
    pageWriting = 1;
    return 1;
  }
  if (dl.finishing && Link_TxAlloc()) {      /* 링이 비었음 = 모든 페이지가 플래시에 들어감 */
    dl.active = dl.finishing = 0;
    dl.linger = 1;
    Link_Ack(dl.pre);
    return 1;
  }
  return 0;
}

/* ---------- Ch9: 플래시 → 흑백 변환 → PC, 원본 CRC ----------
 * 요청 '0''9' Addr[4] Len[4]. Len = 업로드한 파일 크기 (0 = 픽셀 데이터 끝까지).
 * 흑백 프레임들 뒤에 '0''C' Crc[4] Len4[4]: 플래시의 [Addr, Addr + Len4) 를 STM32 CRC 장치로 계산한 값.
 * Len4 = Len 을 4 의 배수로 올림. 그 사이(최대 3 B)는 업로드가 마지막 페이지를 0xFF 로 채워 둔 자리.
 * CRC 는 파일 오프셋 0 부터 4 B 씩 (리틀엔디언 워드) → CRC-32/MPEG-2 를 워드마다 바이트 뒤집어 한 것과 같다.
 * 범위: 헤더 54 B → gap(헤더 뒤 ~ 픽셀 시작) → 행들 → tail(픽셀 끝 ~ Len4), 모두 파일 순서로 읽으면서 누적 */
static void GqPut(const uint8_t *p, uint32_t n)
{
  while (n--) gq[gqHead++ & (GQ_SIZE - 1u)] = *p++;
}

/* p 의 주소 정렬(& 3)이 rb.pos 의 정렬과 같아야 한다. 경계에 걸친 바이트는 crcCarry 로 이어 붙인다 */
static void CrcFeed(const uint8_t *p, uint32_t n)
{
  while (n && (rb.pos & 3u)) {
    crcCarry.b[rb.pos & 3u] = *p++;
    rb.pos++;
    n--;
    if ((rb.pos & 3u) == 0u) rb.crc = HAL_CRC_Accumulate(&hcrc, &crcCarry.w, 1);
  }
  if (n >= 4u) {                             /* 여기서 p 는 4 B 정렬 */
    rb.crc = HAL_CRC_Accumulate(&hcrc, (uint32_t *)(uintptr_t)p, n / 4u);
    p += n & ~3u;
    rb.pos += n & ~3u;
    n &= 3u;
  }
  while (n--) crcCarry.b[rb.pos++ & 3u] = *p++;   /* 다음 조각이 이어서 채움 */
}

static void RbFail(void)
{
  rb.state = RB_IDLE;
  SendNack('9');
}

static uint8_t Ch9Func(const uint8_t *f)
{
  uint32_t len = Be32(f + 7), len4;
  const FlashChip *c = Flash_Chip();

  NewSession();
  if (rb.state || idPending) { Link_Nack('9'); return 1; }
  if (pageWriting || Flash_Busy()) return 0;
  rb.base = Be32(f + 3);
  rb.size = c ? c->size : 0u;                /* 모르는 칩이면 0 → 아래에서 NACK */
  if (rb.size < BMP_HDR || rb.base > rb.size - BMP_HDR || len > rb.size - rb.base || (len && len < BMP_HDR)) {
    Link_Nack('9');
    return 1;
  }
  len4 = (len + 3u) & ~3u;                   /* 0 이면 헤더를 읽은 뒤 픽셀 끝으로 정함 */
  if (len4 > rb.size - rb.base || Flash_Read(rb.base, row[0], BMP_HDR) != HAL_OK) { Link_Nack('9'); return 1; }
  rb.len4 = len4;
  rb.state = RB_HDR;
  return 1;
}

/* 다음 aux 조각(gap 또는 tail) 읽기 시작: [pos, end) 에서 최대 AUX_MAX */
static uint8_t AuxRead(uint32_t end)
{
  rb.auxLen = end - rb.pos < AUX_MAX ? end - rb.pos : AUX_MAX;
  if (Flash_Read(rb.base + rb.pos, aux + (rb.pos & 3u), (uint16_t)rb.auxLen) != HAL_OK) return 0;
  rb.reading = 2;
  return 1;
}

static uint8_t RbStep(void)
{
  uint8_t did = 0, *f, *p;
  uint16_t i;

  uint64_t dataEnd;
  uint32_t k;

  if (rb.state == RB_HDR) {
    if (Flash_Busy() || !Link_TxAlloc()) return 0;
    rb.state = RB_IDLE;
    if (Flash_Error() || Bmp_Parse(row[0] + FLASH_HDR, &rb.bi) != 0 || rb.bi.strideIn > ROW_MAX) { Link_Nack('9'); return 1; }
    dataEnd = (uint64_t)rb.bi.off + (uint64_t)rb.bi.strideIn * rb.bi.rows;   /* off 는 파일 값이라 64 비트로 */
    if (rb.len4 == 0u) rb.len4 = dataEnd > rb.size ? rb.size + 4u : ((uint32_t)dataEnd + 3u) & ~3u;   /* 범위 밖이면 아래에서 NACK */
    /* 행 크기가 4 의 배수여야 모든 행이 같은 정렬(off & 3)로 시작해 CRC 워드를 행 버퍼에서 바로 넣을 수 있다 */
    if ((rb.bi.strideIn & 3u) || dataEnd > rb.len4 || rb.len4 > rb.size - rb.base) { Link_Nack('9'); return 1; }
    Link_Ack('9');
    __HAL_CRC_DR_RESET(&hcrc);
    rb.pos = 0;
    CrcFeed(row[0] + FLASH_HDR, BMP_HDR);    /* 헤더 54 B (row[0] 은 정렬, 오프셋 0) */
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

  k = rb.bi.off & 3u;                                          /* 모든 행의 파일 오프셋 정렬 */
  if (rb.reading && !Flash_Busy()) {                           /* DMA 읽기 끝: 변환 전에 원본을 CRC 에 */
    if (Flash_Error()) { RbFail(); return 1; }
    if (rb.reading == 1u) {
      CrcFeed(row[(rb.next - 1u) & 1u] + k + FLASH_HDR, rb.bi.strideIn);
      rowState[(rb.next - 1u) & 1u] = 2;
    } else {
      CrcFeed(aux + (rb.pos & 3u) + FLASH_HDR, rb.auxLen);
    }
    rb.reading = 0;
    did = 1;
  }
  if (!rb.reading) {                                           /* 다음 읽기: gap → 행(다른 버퍼로) → tail */
    if (rb.pos < rb.bi.off) {
      if (!AuxRead(rb.bi.off)) { RbFail(); return 1; }
      did = 1;
    } else if (rb.next < rb.bi.rows) {
      if (rowState[rb.next & 1u] == 0u) {
        if (Flash_Read(rb.base + rb.pos, row[rb.next & 1u] + k, (uint16_t)rb.bi.strideIn) != HAL_OK) { RbFail(); return 1; }
        rowState[rb.next & 1u] = 1;
        rb.reading = 1;
        rb.next++;
        did = 1;
      }
    } else if (rb.pos < rb.len4) {
      if (!AuxRead(rb.len4)) { RbFail(); return 1; }
      did = 1;
    }
  }
  if (rb.conv < rb.bi.rows && rowState[rb.conv & 1u] == 2u && GQ_SIZE - (gqHead - gqTail) >= rb.bi.strideOut) {
    p = row[rb.conv & 1u] + k + FLASH_HDR;                     /* DMA 가 다음 행을 읽는 동안 이 행을 변환 */
    Bmp_GrayRow(p, rb.bi.w, rb.bi.strideOut);
    GqPut(p, rb.bi.strideOut);
    rowState[rb.conv & 1u] = 0;
    rb.conv++;
    did = 1;
  }
  /* 256 B 씩 잘라 프레임으로. 마지막 프레임은 0 으로 채움(PC 는 bfSize 만큼만 저장) */
  while ((gqHead - gqTail >= FLASH_PAGE || (rb.conv == rb.bi.rows && gqHead != gqTail)) && (f = Link_TxAlloc()) != NULL) {
    f[1] = '0';
    f[2] = '9';
    f[3] = (uint8_t)(rb.idx >> 8);
    f[4] = (uint8_t)rb.idx;
    for (i = 0; i < FLASH_PAGE; i++) f[5u + i] = (gqHead != gqTail) ? gq[gqTail++ & (GQ_SIZE - 1u)] : 0u;
    Link_TxFrame(f, 4u + FLASH_PAGE);
    rb.idx++;
    did = 1;
  }
  /* 흑백을 다 보냈고 CRC 범위도 다 읽었으면 '0''C' Crc[4] Len4[4] */
  if (rb.conv == rb.bi.rows && gqHead == gqTail && !rb.reading && rb.pos == rb.len4 && (f = Link_TxAlloc()) != NULL) {
    f[1] = '0';
    f[2] = 'C';
    f[3] = (uint8_t)(rb.crc >> 24); f[4] = (uint8_t)(rb.crc >> 16); f[5] = (uint8_t)(rb.crc >> 8); f[6] = (uint8_t)rb.crc;
    f[7] = (uint8_t)(rb.len4 >> 24); f[8] = (uint8_t)(rb.len4 >> 16); f[9] = (uint8_t)(rb.len4 >> 8); f[10] = (uint8_t)rb.len4;
    Link_TxFrame(f, 10);
    rb.state = RB_IDLE;
    did = 1;
  }
  return did;
}

/* ---------- Ch6: SPI2 클럭 '0''6' Div (2 / 4 / 8 = 25 / 12.5 / 6.25 MHz) ---------- */
static uint8_t Ch6Func(const uint8_t *f)
{
  NewSession();
  if (rb.state || idPending) { Link_Nack('6'); return 1; }
  if (pageWriting || Flash_Busy()) return 0; /* 쓰던 페이지/블록 지우기가 끝날 때까지 큐에 둔다 */
  if (Flash_SetClockDiv(f[3]) != HAL_OK) { Link_Nack('6'); return 1; }
  Link_Ack('6');
  return 1;
}

/* ---------- Ch7: baud 전환 '0''7' Baud[4] Over8 ---------- */
static uint8_t Ch7Func(const uint8_t *f)
{
  uint32_t baud = Be32(f + 3);

  NewSession();
  if (rb.state || idPending || !Link_BaudOk(baud, f[7])) { Link_Nack('7'); return 1; }
  Link_Ack('7');                             /* ACK 는 지금 baud 로, 다 나간 뒤 Link_Poll 이 전환 */
  Link_SetBaud(baud, f[7]);
  return 1;
}

/* ---------- uart_link 훅 ---------- */
uint16_t App_FrameLen(const uint8_t *h, uint16_t n)
{
  switch (h[2]) {
  case '0': return 5u;                                 /* STX '0''0' ETX CHK */
  case '6': return 6u;                                 /* STX '0''6' Div ETX CHK */
  case '7': return 10u;                                /* STX '0''7' Baud[4] Over8 ETX CHK */
  case '8':                                            /* 데이터 262 / 시작 16 (0x20 0x31 idx Addr[4] Size[4]) */
    if (!dl.active && !dl.linger) return 16u;
    if (n < LINK_PEEK) return LINK_LEN_MORE;
    if (IsStart(h)) return 16u;
    return (dl.active || IsLastDup(h)) ? LINK_FRAME_MAX : 16u;
  case '9': return 13u;                                /* STX '0''9' Addr[4] Len[4] ETX CHK */
  default:  return 0u;
  }
}

uint8_t App_Dispatch(const uint8_t *f)
{
  if (nackPending) return 0;                 /* 직전 오류 NACK 를 먼저 보낸 뒤 새 명령 처리 */
  switch (f[2]) {
  case '0': return Ch0Func();
  case '6': return Ch6Func(f);
  case '7': return Ch7Func(f);
  case '8':
    if (IsStart(f)) {                        /* 업로드 중 새 시작 = PC 재시작 또는 시작 ACK 유실: 지금 것을 버리고 새로 */
      if (dl.active) DlAbort();
      return Ch8Start(f);                    /* 쓰던 페이지가 끝날 때까지 0 (큐에 둠) */
    }
    if (dl.active) return Ch8Data(f);
    if (IsLastDup(f)) { Link_Ack(dl.pre); return 1; }   /* 마지막 ACK 가 사라짐: 다시 쓰지 않고 ACK 만 */
    return Ch8Start(f);
  default:  return Ch9Func(f);
  }
}

uint8_t App_Poll(void)
{
  uint8_t did = 0;

  if (nackPending && Link_TxAlloc()) {
    nackPending = 0;
    Link_Nack(nackIdx);
    did = 1;
  }
  did |= DlStep();
  did |= RbStep();
  did |= IdStep();
  return did;
}
