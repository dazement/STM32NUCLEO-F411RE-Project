/* 호스트 도구: 펌웨어 bmp_gray.c 로 BMP 파일 하나를 흑백으로 바꾼다 (test_gray_match.py 가 빌드해서 씀).
 * 순서는 펌웨어 app.c RbStep 과 같다: 흑백 헤더 → 행마다 Bmp_GrayRow (제자리 변환).
 *   gray_file in.bmp out.bmp     종료 코드 0 = 성공, 2 = 지원 안 하는 BMP, 1 = 파일 오류 */
#include <stdio.h>
#include <stdlib.h>
#include "bmp_gray.h"

int main(int argc, char **argv)
{
  static uint8_t b[16u << 20];
  uint8_t h[GRAY_HDR];
  BmpInfo bi;
  FILE *f, *o;
  size_t n;
  uint32_t r;

  if (argc != 3 || (f = fopen(argv[1], "rb")) == NULL) return 1;
  n = fread(b, 1, sizeof b, f);
  fclose(f);
  if (n < BMP_HDR || Bmp_Parse(b, &bi) != 0) return 2;
  if (bi.off + (uint64_t)bi.strideIn * bi.rows > n) return 2;
  if ((o = fopen(argv[2], "wb")) == NULL) return 1;
  Bmp_GrayHeader(&bi, h);
  fwrite(h, 1, GRAY_HDR, o);
  for (r = 0; r < bi.rows; r++) {
    uint8_t *p = b + bi.off + r * bi.strideIn;
    Bmp_GrayRow(p, bi.w, bi.strideOut);
    fwrite(p, 1, bi.strideOut, o);
  }
  fclose(o);
  return 0;
}
