/* bmp_gray.c 호스트 테스트:  clang -I../Core/Inc test_bmp_gray.c ../Core/Src/bmp_gray.c -o /tmp/t && /tmp/t */
#include <assert.h>
#include <stdio.h>
#include "bmp_gray.h"

static uint32_t rd32(const uint8_t *p) { return p[0] | p[1] << 8 | p[2] << 16 | (uint32_t)p[3] << 24; }

int main(void)
{
  uint8_t h[BMP_HDR] = {'B', 'M'}, out[GRAY_HDR];
  BmpInfo bi;

  h[10] = 54;                                     /* bfOffBits */
  h[14] = 40;                                     /* biSize */
  h[18] = 3;                                      /* 폭 3 px */
  h[22] = 0xFE; h[23] = h[24] = h[25] = 0xFF;     /* 높이 -2 (top-down) */
  h[26] = 1;
  h[28] = 24;
  assert(Bmp_Parse(h, &bi) == 0);
  assert(bi.w == 3 && bi.h == -2 && bi.rows == 2 && bi.off == 54 && bi.strideIn == 12 && bi.strideOut == 4);

  Bmp_GrayHeader(&bi, out);
  assert(out[0] == 'B' && out[1] == 'M' && rd32(out + 2) == GRAY_HDR + 8 && rd32(out + 10) == GRAY_HDR);
  assert(out[28] == 8 && (int32_t)rd32(out + 22) == -2 && rd32(out + 34) == 8 && rd32(out + 46) == 256);
  assert(out[54 + 4 * 200] == 200 && out[55 + 4 * 200] == 200 && out[56 + 4 * 200] == 200 && out[57 + 4 * 200] == 0);

  /* 흰색, 빨강, 파랑 (BMP 는 B,G,R 순서) + 패딩 3 B */
  uint8_t r[12] = {255, 255, 255, 0, 0, 255, 255, 0, 0, 9, 9, 9};
  Bmp_GrayRow(r, 3, 4);
  assert(r[0] == 255 && r[1] == 77 && r[2] == 29 && r[3] == 0);

  h[28] = 32; assert(Bmp_Parse(h, &bi) != 0);     /* 32-bit 거부 */
  h[28] = 24; h[18] = 0; assert(Bmp_Parse(h, &bi) != 0);   /* 폭 0 거부 */
  h[18] = 3; h[30] = 1; assert(Bmp_Parse(h, &bi) != 0);    /* RLE 압축 거부 */
  puts("bmp_gray OK");
  return 0;
}
