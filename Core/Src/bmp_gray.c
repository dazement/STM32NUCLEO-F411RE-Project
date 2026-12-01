#include "bmp_gray.h"
#include <string.h>

static uint32_t Rd32(const uint8_t *p) { return p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24; }
static uint16_t Rd16(const uint8_t *p) { return (uint16_t)(p[0] | p[1] << 8); }

static void Wr32(uint8_t *p, uint32_t v)
{
  p[0] = (uint8_t)v;
  p[1] = (uint8_t)(v >> 8);
  p[2] = (uint8_t)(v >> 16);
  p[3] = (uint8_t)(v >> 24);
}

int Bmp_Parse(const uint8_t *h, BmpInfo *bi)
{
  int32_t w = (int32_t)Rd32(h + 18), ht = (int32_t)Rd32(h + 22);

  /* 플래시 내용은 PC 가 보낸 것 = 신뢰 경계. 폭/높이 상한이 있어야 stride 계산이 넘치지 않는다 */
  if (h[0] != 'B' || h[1] != 'M' || Rd32(h + 14) < 40u || Rd16(h + 28) != 24u || Rd32(h + 30) != 0u) return -1;
  if (w <= 0 || w > 0xFFFF || ht == 0 || ht > 0xFFFF || ht < -0xFFFF || Rd32(h + 10) < BMP_HDR) return -1;
  bi->w = (uint32_t)w;
  bi->h = ht;
  bi->rows = (uint32_t)(ht < 0 ? -ht : ht);
  bi->off = Rd32(h + 10);
  bi->strideIn = (bi->w * 3u + 3u) & ~3u;
  bi->strideOut = (bi->w + 3u) & ~3u;
  return 0;
}

void Bmp_GrayHeader(const BmpInfo *bi, uint8_t *o)
{
  uint32_t i, img = bi->strideOut * bi->rows;

  memset(o, 0, GRAY_HDR);
  o[0] = 'B';
  o[1] = 'M';
  Wr32(o + 2, GRAY_HDR + img);   /* bfSize */
  Wr32(o + 10, GRAY_HDR);        /* bfOffBits */
  Wr32(o + 14, 40);              /* biSize */
  Wr32(o + 18, bi->w);
  Wr32(o + 22, (uint32_t)bi->h);
  o[26] = 1;                     /* biPlanes */
  o[28] = 8;                     /* biBitCount */
  Wr32(o + 34, img);             /* biSizeImage */
  Wr32(o + 46, 256);             /* biClrUsed */
  for (i = 0; i < 256u; i++) o[54 + 4 * i] = o[55 + 4 * i] = o[56 + 4 * i] = (uint8_t)i;
}

void Bmp_GrayRow(uint8_t *p, uint32_t w, uint32_t strideOut)
{
  uint32_t i;

  /* p[i] 쓰기는 항상 아직 읽을 p[3i..] 보다 앞이라 제자리 변환이 안전. 77+150+29 = 256 이라 흰색 = 255 */
  for (i = 0; i < w; i++) {
    const uint8_t *s = p + 3 * i;   /* B, G, R */
    p[i] = (uint8_t)((29u * s[0] + 150u * s[1] + 77u * s[2] + 128u) >> 8);
  }
  for (; i < strideOut; i++) p[i] = 0;
}
