/* 응용 계층: 채널 '00' JEDEC ID, '08' PC → 플래시 업로드, '09' 플래시 → 흑백 변환 → PC.
 * 프레임 입력은 uart_link.h 의 App_* 훅으로 받는다. */
#ifndef APP_H
#define APP_H

#include <stdint.h>

uint8_t App_Poll(void);   /* 각 채널 상태 머신을 한 걸음씩. 1 = 할 일 있었음 */

#endif
