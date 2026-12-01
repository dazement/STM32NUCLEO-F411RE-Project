/* 24-bit BMP → 8-bit 흑백 BMP (HAL 없음, PC 에서도 테스트 가능) */
#ifndef BMP_GRAY_H
#define BMP_GRAY_H

#include <stdint.h>

#define BMP_HDR  54u                  /* 14 B 파일 헤더 + 40 B 정보 헤더 */
#define GRAY_HDR (54u + 256u * 4u)    /* + 256 색 회색 팔레트 = 1078 B */

typedef struct {
  uint32_t w, rows;                   /* 폭(px), 행 수 |높이| */
  int32_t  h;                         /* 원본 높이 그대로(음수 = top-down). 출력 헤더에 그대로 써서 행 순서 유지 */
  uint32_t off;                       /* 픽셀 데이터 시작 오프셋 */
  uint32_t strideIn, strideOut;       /* 4 B 정렬된 한 행의 바이트 수 */
} BmpInfo;

int  Bmp_Parse(const uint8_t *hdr54, BmpInfo *bi);              /* 0 = 지원(24-bit 무압축), -1 = 거부 */
void Bmp_GrayHeader(const BmpInfo *bi, uint8_t *out);           /* out[GRAY_HDR] */
void Bmp_GrayRow(uint8_t *row, uint32_t w, uint32_t strideOut); /* BGR 행을 제자리에서 Y 로 바꾸고 패딩 0 */

#endif
