# NUCLEO-F411RE BMP 파이프라인

PC 에서 24-bit BMP 를 UART 로 보내 W25Q32 SPI 플래시에 저장하고, MCU 가 플래시에서 다시 읽어 8-bit 흑백 BMP 로 바꿔 PC 로 돌려보내는 프로젝트.

```
PC ──UART(부팅 115200 → 921600 등)──▶ MCU ──SPI──▶ W25Q32 (4 MiB)
PC ◀──UART────────── MCU ◀──SPI── (행 단위 읽기 → 흑백 변환)
```

## 하드웨어

| 항목 | 설정 |
|---|---|
| 보드 | NUCLEO-F411RE, SYSCLK 100 MHz (ST-LINK 8 MHz HSE bypass → PLL), APB1 50 MHz |
| 플래시 | Winbond W25Q32 (JEDEC ID `EF 40 16`) |
| SPI | SPI2 master, mode 3 (CPOL=1, CPHA=2nd edge). 부팅 6.25 MHz → PC 명령('0''6')으로 12.5 / 25 MHz (PCLK1 50 MHz / 8, 4, 2) |
| UART | USART2 8N1, 부팅 115200 → PC 명령('0''7')으로 전환. ST-LINK 가상 COM 포트 (PA2 TX / PA3 RX) |
| 타이머 | TIM3, 10 µs 틱 (100 MHz / 1000, 플래시 쓰기·지우기 완료 대기용, 한 번에 최대 655 ms) |

### 배선

| W25Q32 | NUCLEO-F411RE |
|---|---|
| CLK | PB13 (SPI2_SCK) |
| DO (MISO) | PB14 (SPI2_MISO) |
| DI (MOSI) | PB15 (SPI2_MOSI) |
| /CS | PC6 (GPIO) |
| VCC, /WP, /HOLD | 3.3 V |
| GND | GND |

## 폴더 구조

```
Core/Inc, Core/Src
  main.c         CubeMX 초기화, 모듈 연결(Flash_Init / Link_Start), HAL 콜백, 메인 루프 (Link_Poll → Link_RxParse → App_Poll → __WFI)
  app.c          채널 0/6/7/8/9 상태 머신 (JEDEC ID, SPI 클럭, baud, 업로드, 흑백 변환·CRC). App_* 훅으로 프레임을 받음
  uart_link.c    UART 링크: RX DMA → 원형 큐, 프레임 해석(STX/ETX/CHK, 시간 초과), TX 핑퐁, ACK/NACK, baud 전환·복귀
  spi_flash.c    SPI NOR 드라이버 (인터럽트로 진행하는 논블로킹 상태 머신) + 칩 표(chips[], 지금은 W25Q32)
  bmp_gray.c     BMP 헤더 검사, 흑백 헤더 생성, 행 단위 변환 (HAL 없음)
pc/
  bmp_link.py    PC 쪽 명령 (id / upload / gray / run / test)
  test_bmp_gray.c  bmp_gray.c 호스트 단위 테스트
  test_spi_flash.c spi_flash.c 호스트 단위 테스트 (SPI/TIM 대역: 명령 순서, WIP 대기·실패 판정, 칩 확인)
  test_gray_match.py + gray_file.c   bmp_gray.c == run 의 PC 기준값 확인
  test_link_sim.py + sim/            실제 uart_link.c/app.c 를 PC 에서 돌려 손실·지연 속 프로토콜 확인
FinalProject.ioc   STM32CubeMX 설정
```

### 계층

```
 main.c   CubeMX 초기화 · HAL 콜백(하나씩) · 메인 루프(WFI 한 곳)
   │  Flash_Init(&hspi2, &htim3, CS 핀, Wake)  /  Link_Start(&huart2, Wake)
   │  HAL_SPI_*/HAL_TIM_PeriodElapsed → Flash_Spi*/Flash_TimElapsed,  HAL_UART* → Link_RxEvent/TxCplt/Error
   ▼
 app.c    채널 처리. Flash_* · Link_* · Bmp_* 를 부르고, App_FrameLen/App_Dispatch 훅으로 프레임을 받음
   │
   ├─ uart_link.c   받은 UART 핸들만 씀. 끝나면 Wake() 로 알림
   ├─ spi_flash.c   받은 SPI·TIM 핸들, CS 핀만 씀. 칩 값은 Flash_Chip() (JEDEC ID 로 고른 표 항목)
   └─ bmp_gray.c    HAL 없음
```

- `uart_link.c` / `spi_flash.c` 는 `hspi2`·`htim3`·`huart2`·`gEvent` 같은 main.c 전역을 모른다. 초기화 때 받은 핸들과 알림 함수만 쓴다.
- HAL 콜백은 main.c 에만 하나씩 있다. 모듈의 처리 함수는 받은 핸들이 자기 것이 아니면 바로 돌아온다 (같은 콜백에 다른 SPI/UART/TIM 을 더해도 됨).
- `gEvent` 는 main.c 안의 `static`. 모듈은 ISR 에서 `Wake()` 를 불러 "할 일이 생김"만 알린다.

## 빌드와 실행

### 펌웨어
STM32CubeIDE 에서 이 폴더를 Import → *Existing Projects into Workspace* 로 열고 빌드한 뒤 보드에 올린다.

### PC
```bash
pip3 install pyserial
```

```bash
python3 pc/bmp_link.py /dev/cu.usbmodemXXXX id              # 배선 확인: JEDEC ID 출력
python3 pc/bmp_link.py /dev/cu.usbmodemXXXX upload in.bmp   # PC → 플래시
python3 pc/bmp_link.py /dev/cu.usbmodemXXXX gray out.bmp    # 플래시 → 흑백 변환 → PC
python3 pc/bmp_link.py /dev/cu.usbmodemXXXX run in.bmp --label 921k-w8   # 측정·검증 (기본 921600, window 8)
python3 pc/bmp_link.py /dev/cu.usbmodemXXXX run in.bmp --baud 2000000 --gray-baud 1000000   # 업로드 2 M, 흑백 1 M
```

`run` 은 upload → gray 를 이어서 하고 다음을 한다.
- 업로드, 흑백 수신, 전체 걸린 시간과 KiB/s 출력
- 받은 흑백 BMP 를 PC 에서 같은 식(`bmp_gray.c` 와 같은 계산)으로 만든 기준값과 바이트 단위로 비교
- **Flash CRC**: MCU 가 흑백 변환 중 플래시의 원본을 STM32 CRC 장치로 누적해 보낸 값과, PC 가 파일로 같은 계산을 한 값을 비교
- 둘 다 맞아야 result PASS
- `pc/results/timings.csv` 에 `time, label, baud, gray_baud, spi, window, file, bytes, upload_s, retx, gray_s, total_s, flash_crc, result, note` 한 줄 추가 (통신 실패도 FAIL 로 기록)
- 받은 파일은 `pc/results/<이름>_gray.bmp` (`--out` 으로 변경)

- Windows 는 포트 자리에 `COM5` 처럼 쓴다 (장치 관리자 → 포트 → STLink Virtual COM Port).
- `--addr 0x10000` 으로 플래시 시작 주소를 바꿀 수 있다 (64 KB 블록 정렬). 기본값 0.
- `--spi 6.25 | 12.5 | 25` (기본 6.25): 연결할 때 SPI2 클럭을 바꾸고 JEDEC ID 가 `ef 40 16` 인지 확인한다. 아니면 그 클럭에서 배선이 불안정한 것이므로 중단.
  끝나면 6.25 MHz 로 되돌린다. 브레드보드에서는 `id` 와 `run` PASS 로 클럭마다 확인할 것.
- `--baud` (기본 921600): 보드는 늘 115200 으로 부팅한다. 명령마다 PC 가 115200 으로 연결을 확인하고 `'0''7'` 로 `--baud` 로 바꾼 뒤
  새 baud 에서 다시 확인하고, 끝나면 115200 으로 되돌린다. 펌웨어를 다시 굽지 않고 한 펌웨어로 속도를 비교할 수 있다.
- `--gray-baud` (run): 업로드는 `--baud` 로 하고, 끝나면 `'0''7'` 로 이 baud(OVER16)로 바꾼 뒤 흑백을 받는다. 생략하면 `--baud` 그대로.
  전환(ACK + 새 baud 에서 ID 확인) 시간은 upload_s / gray_s 에 넣지 않고 total_s 에만 들어간다. 전환이 거부되면 흑백을 받지 않고 FAIL.
- `--over8`: USART oversampling 8 로 전환 (oversampling 16 의 한계 3.125 Mbaud 를 넘길 때). 아래 오차 표 참고.
- 보드가 다른 baud 에 남아 있으면(PC 프로그램이 중간에 죽은 경우) 보드가 5초 뒤 115200 으로 돌아오므로, PC 는 기다렸다가 다시 연결한다.

#### baud 오차 (PCLK1 = APB1 = 50 MHz, HAL `UART_BRR_SAMPLING16/8` 계산 그대로)

| 목표 baud | OVER16 실제 | 오차 | OVER8 실제 | 오차 |
|---|---|---|---|---|
| 115,200 | 115,207 | +0.01 % | 115,207 | +0.01 % |
| 230,400 | 230,415 | +0.01 % | 230,415 | +0.01 % |
| 460,800 | 462,963 | +0.47 % | 462,963 | +0.47 % |
| 921,600 | 925,926 | +0.47 % | 925,926 | +0.47 % |
| 1,000,000 | 1,000,000 | 0 % | 1,000,000 | 0 % |
| 1,500,000 | 1,515,152 | +1.01 % | 1,515,152 | +1.01 % |
| 2,000,000 | 2,000,000 | 0 % | 2,000,000 | 0 % |
| 3,000,000 | 2,941,176 | −1.96 % | 2,941,176 | −1.96 % |

- 50 MHz 에서는 2 Mbaud 가 **oversampling 16 으로도 정확**하다 (50 MHz / 16 / 2 M = 1.5625 = BRR 1 + 9/16). OVER8 은 같은 값을 내지만
  잡음에 덜 강하므로, 2 Mbaud 는 기본(OVER16)으로 먼저 재 보고 `--over8` 은 비교용으로 쓴다.
- 펌웨어는 오차가 2 % 를 넘거나 USARTDIV < 1 (OVER16 은 3.125 M, OVER8 은 6.25 M 초과)인 요청을 NACK 한다.
- 위 표는 MCU 쪽만이다. ST-LINK 가상 COM 포트 쪽 칩에도 자체 baud 오차와 지원 한계가 있고, 이건 보드에서만 확인할 수 있다.

### 보드 없이 점검
```bash
python3 pc/bmp_link.py test
```

```bash
cd pc && clang -I../Core/Inc test_bmp_gray.c ../Core/Src/bmp_gray.c -o /tmp/t && /tmp/t
cd pc && cc -Wall -Wextra -Werror -Isim -I../Core/Inc test_spi_flash.c ../Core/Src/spi_flash.c -o /tmp/tf && /tmp/tf
```

```bash
python3 pc/test_gray_match.py   # 펌웨어 bmp_gray.c 와 run 의 PC 기준값이 같은 바이트인지 (BMP 49개)
python3 pc/test_link_sim.py     # Go-Back-N, baud/SPI 전환, 블록 지우기, Flash CRC: 손실/깨짐/바이트 일부 손실/지연/플래시 변조 (약 2분)
```

`test_link_sim.py` 는 `Core/Src/uart_link.c`, `app.c`, `bmp_gray.c` 를 `pc/sim/` 의 HAL·플래시 대역과 함께
PC 용 라이브러리로 빌드한다. 플래시 대역은 NOR 처럼 동작하고(지우지 않고 쓰면 값이 틀림) 쓰기·지우기 시간을 흉내 낸다.
`spi_flash.c` 자체는 `test_spi_flash.c` 가 SPI·TIM 대역으로 확인한다 (보낸 명령 바이트, 타이머 ARR, WIP 확인 횟수).

## 통신 규약

프레임: `STX(0x02) payload ETX(0x03) CHK`. CHK 는 payload 바이트 합의 하위 8비트.

| 채널 | PC → MCU | MCU → PC |
|---|---|---|
| `'0''0'` JEDEC ID | `'0' '0'` | `'0' '0' id[3]` |
| `'0''6'` SPI 클럭 | `'0' '6' Div` (2 / 4 / 8 = 25 / 12.5 / 6.25 MHz) | ACK `'6'` (플래시가 idle 이 될 때까지 미룬 뒤) / NACK `'6'` |
| `'0''7'` baud 전환 | `'0' '7' Baud[4] Over8` (Over8 = 0 / 1) | ACK `'7'` (지금 baud 로 보낸 뒤 전환) / NACK `'7'` |
| `'0''8'` 시작 | `'0' '8' 0x20 0x31 0x00 Addr[4] Size[4]` | ACK 0 |
| `'0''8'` 데이터 | `'0' '8' idx data[256]` (idx 는 1 부터, 255 다음 0) | ACK idx (누적: idx 까지 다 받음) |
| `'0''9'` 흑백 요청 | `'0' '9' Addr[4] Len[4]` (Len = 업로드한 파일 크기, 0 = 픽셀 끝까지) | ACK `'9'`, `'0' '9' idxH idxL data[256]` 반복, 끝에 `'0' 'C' Crc[4] Len4[4]` |

- ACK = `0x79 idx`, NACK = `0x1F idx`. 주소, 크기, baud 는 빅엔디언.
- 업로드 중에 `'0''8'` 이 아닌 명령(`'0''0'`, `'0''6'`, `'0''7'`, `'0''9'`)이 오면 PC 가 업로드 도중 사라졌다가 새로 연결한 것으로 보고, 남은 업로드를 버린 뒤 처리한다.
- 흑백 데이터의 첫 프레임은 흑백 BMP 헤더로 시작한다. PC 는 헤더의 `bfSize` 만큼만 저장하고, 마지막 프레임의 남는 자리(0)는 버린다.

## 동작 방식

### 업로드 (PC → 플래시)
- **슬라이딩 윈도우 (Go-Back-N)**: PC 는 ACK 를 기다리지 않고 확인 안 된 프레임을 최대 W 개(`--window`, 기본 8, 1~64)까지 보낸다.
  ACK 는 누적이라 ACK idx 를 받으면 idx 까지 확인된 것으로 본다.
  가장 오래된 미확인 프레임이 3초 안에 확인 안 되면 그 프레임부터 다시 보내고, 진전 없이 5번 넘게 그러면 중단한다.
  `--window 1` 은 예전 Stop-and-Wait 와 같다. 시작 프레임은 늘 Stop-and-Wait.
- MCU 는 기다리는 번호(직전 번호 + 1)가 아닌 프레임을 **응답 없이 버린다** (앞 프레임이 빠졌거나 재전송된 옛 프레임). 체크섬이 틀린 프레임도 마찬가지.
- 직전에 받은 번호가 다시 오면 쓰지 않고 ACK 만 다시 보낸다 (ACK 가 사라진 경우).
- **조기 ACK**: 페이지 버퍼가 16개 링이라, 받은 256 B 를 빈 버퍼에 복사하자마자 ACK 를 보낸다. 블록을 지우는 동안에도 링만큼 받아 둔다.
  링이 가득 차면 프레임을 RX 큐에 둔 채 ACK 를 미룬다 (64 KB 지우기 typ 150 ms 동안). PC 시간 초과 3초는 지우기 max 2초보다 길다.
- **마지막 ACK 만은 모든 페이지가 플래시에 들어간 뒤** 보낸다. 따라서 PC 가 마지막 ACK 를 받으면 저장이 끝난 것이다.
- 업로드가 끝난 뒤에도 마지막 번호를 기억해서, 마지막 ACK 가 사라져 PC 가 마지막 프레임을 다시 보내면 ACK 만 다시 보낸다.
- 업로드 중에 시작 프레임이 오면(시작 ACK 가 사라져 PC 가 다시 보냈거나 PC 재시작) 지금 업로드를 버리고 새로 시작한다.
- 이 두 가지를 위해 링크 계층이 프레임 앞 16 B 를 보고 길이를 정한다. 시작 프레임은 `0x20 0x31 0x00` 과 ETX·체크섬까지 맞아야 시작으로 본다.

### 플래시 드라이버
- 모든 함수는 전송을 시작만 하고 바로 돌아온다. 다음 단계는 SPI 완료 콜백과 TIM3 인터럽트가 이어서 진행한다.
  `WREN → WEL 확인(RDSR) → 64 KB 블록 지우기(D8h) → WIP 대기 → WREN → WEL 확인(RDSR) → 페이지 쓰기(02h) → WIP 대기`
- 64 KB 블록의 첫 페이지를 쓸 때만 그 블록을 지운다. 블록 시작부터 순서대로 쓰는 업로드에 맞춘 방식이라 시작 주소는 64 KB 정렬이어야 한다 (아니면 NACK).
  4 KB 섹터(20h, typ 45 ms × 16 = 720 ms) 대신 블록 한 번(typ 150 ms)으로 64 KB 당 지우기 시간이 약 1/5.
- **칩 표**: JEDEC ID, 크기, 페이지·블록 크기, 지우기 명령, 대기 시간(typ / max / 확인 간격)은 `spi_flash.c` 의 `chips[]` 한곳에 있다.
  `Flash_Init` 이 부팅 때 JEDEC ID 읽기를 시작하고, 끝나면 표에서 찾아 `Flash_Chip()` 을 정한다. ID 를 읽을 때마다(`'0''0'`) 다시 확인하므로
  부팅 때 배선이 헐거웠어도 PC 의 `id` 한 번으로 복구된다. 표에 없는 ID 면 `Flash_Chip() == NULL`: 업로드·흑백은 NACK, ID 읽기와 SPI 클럭 변경은 된다.
  `app.c` 의 블록 정렬·범위 검사는 표의 `block`, `size` 를 쓴다. 칩을 더하려면 표에 한 줄 추가 (페이지 256 B, 블록 2 의 거듭제곱, 대기 시간이 10 µs 틱 16 비트 타이머에 들어가야 받음).
- **WIP 지연 폴링**: 데이터시트 typ 에 첫 확인, 이후 일정 간격, max 를 넘겨도 WIP 면 실패 (W25Q32JV: tPP typ 0.4 / max 3 ms, tBE2 typ 150 ms / max 2 s).

  | 작업 | 첫 확인 | 이후 간격 | 실패 판정 |
  |---|---|---|---|
  | 페이지 쓰기 | 400 µs (40 틱) | 100 µs (10 틱) | 26회 → 3.0 ms |
  | 64 KB 블록 지우기 | 150 ms (15000 틱) | 5 ms (500 틱) | 370회 → 2.0 s |

- SPI2 클럭은 `'0''6'` 으로 바꾼다. 플래시가 idle(전송도 WIP 대기도 없음)일 때만 `HAL_SPI_Init` 으로 prescaler 를 다시 쓴다.
  W25Q32 의 Read(03h)는 50 MHz 까지라 25 MHz 는 칩 한계 안이고, 남는 위험은 배선(브레드보드 점퍼)이다.

- 1~4 B 명령은 인터럽트 전송, 260 B 페이지와 읽기는 DMA 전송.

### 흑백 변환 (플래시 → PC)
- 행 버퍼 2개를 번갈아 쓴다. 다음 행을 플래시에서 읽는 동안 현재 행을 변환한다.
- 변환은 같은 버퍼 안에서 한다: `Y = (29·B + 150·G + 77·R + 128) >> 8` (77+150+29 = 256 이라 흰색 = 255).
- 출력은 8-bit BMP: 헤더 54 B + 256색 회색 팔레트 1024 B. 원본 높이 부호를 그대로 써서 top-down 이미지도 행 순서가 유지된다.
- 변환 결과는 8 KB 큐에 모았다가 256 B 프레임으로 잘라 보낸다.

### Flash CRC (원본 검증)
- 흑백 읽기 중 플래시에서 읽은 원본을 **변환 전에** `HAL_CRC_Accumulate` 로 누적한다. 범위는 업로드한 파일 전체 `[Addr, Addr + Len4)`:
  헤더 54 B → gap(헤더 뒤 ~ 픽셀 시작, 256 B 조각) → 행들 → tail(픽셀 끝 ~ Len4, 256 B 조각), 모두 파일 순서.
  흑백 변환에 필요 없는 gap/tail 도 CRC 를 위해 읽는다.
- `Len4` = 파일 크기를 4 의 배수로 올린 값. 그 사이(최대 3 B)는 업로드가 마지막 페이지를 채운 0xFF.
- STM32F4 CRC 장치: CRC-32 (0x04C11DB7), 초기값 0xFFFFFFFF, 반사/xor 없음, 32 비트 워드를 MSB 먼저.
  메모리 워드는 리틀엔디언이라 PC 는 파일을 4 B 씩 뒤집어 CRC-32/MPEG-2 로 계산한다 (`bmp_link.stm32_crc`, 워드 `0x12345678` → `0xDF8A8A2B`).
- 워드는 파일 오프셋 0 기준 4 B 단위다. 픽셀 시작(`bfOffBits`, 보통 54 = 4·13 + 2)이 4 의 배수가 아니므로,
  행 버퍼를 `off & 3` 만큼 밀어 읽어 파일 오프셋과 메모리 주소의 정렬을 맞추고(행 크기는 4 의 배수라 모든 행이 같은 정렬), 경계에 걸친 바이트만 이어 붙인다.
  그래서 `HAL_CRC_Accumulate` 에는 늘 4 B 정렬 포인터가 들어간다 (`test_link_sim.py` 가 확인).

### UART
- 수신: `HAL_UARTEx_ReceiveToIdle_DMA` 를 512 B circular 로 건다. HT / TC / IDLE 이벤트마다 새 바이트를 32 KB 원형 큐로 옮긴다 (윈도우 64 프레임 = 16.8 KB).
- 송신: 264 B 버퍼 2개 핑퐁. 하나를 DMA 가 보내는 동안 다른 하나를 채운다.
- UART 오류(ORE/FE/NE)로 수신이 멈추면 다시 시작한다. 잃은 바이트는 PC 재전송으로 복구된다.
- 프레임이 200 ms 넘게 끊기면(바이트 일부가 사라진 경우) **RX 큐만 비운다**. 업로드 상태는 그대로라, PC 가 시간 초과 뒤 확인된 다음 프레임부터 다시 보내면 이어진다.
- baud 전환: `'0''7'` 의 ACK 가 다 나간 뒤 main 루프(`Link_Poll`)에서 `HAL_UART_Abort` → `HAL_UART_Init` → DMA 수신 재시작.
  부팅 baud 가 아닐 때 5초(`LINK_REVERT_MS`) 동안 유효한 수신 프레임도 송신도 없으면 부팅 baud(115200)로 돌아간다.

### 메인 루프
할 일이 없으면 `__WFI()` 로 다음 인터럽트까지 잔다.

### RAM 사용량

`arm-none-eabi-gcc -Os` 빌드 (`arm-none-eabi-size -A`, `nm --size-sort`), STM32F411RE RAM 128 KiB:

| 항목 | 크기 |
|---|---|
| `.data` | 12 B |
| `.bss` | 59,940 B |
| 힙 + 스택 최소 (`_Min_Heap_Size` 0x200 + `_Min_Stack_Size` 0x400) | 1,536 B |
| **합계** | **61,488 B (60.0 KiB, 47 %)** — 남는 약 67 KiB 는 스택이 아래로 자랄 수 있는 자리 |

큰 버퍼:

| 버퍼 | 크기 | 용도 |
|---|---|---|
| `rxQ` (uart_link.c) | 32,772 B | UART 수신 원형 큐 (window 64 = 16.8 KB) |
| `row` (app.c) | 12,304 B | 흑백 행 버퍼 2 개 × (4 + 6144 + 4) |
| `gq` (app.c) | 8,192 B | 흑백 송신 큐 |
| `page` (app.c) | 4,160 B | 업로드 페이지 링 16 × 260 |
| `txBuf` / `rxDma` / `aux` / `frm` | 528 / 512 / 264 / 262 B | TX 핑퐁, RX DMA circular, CRC gap/tail 조각, 프레임 한 개 |

## 지원 범위와 제한

- 입력: 24-bit 무압축 BMP 만. 폭 1~65535, 높이 ±65535, 플래시 범위 안에 있어야 한다. 아니면 NACK.
- 한 행 최대 6144 B (폭 2048 px).
- 이미지 크기 ≤ 4 MiB − 시작 주소. 시작 주소는 64 KB 정렬.
- 마지막 블록의 나머지(이미지 끝 ~ 블록 끝, 최대 64 KB − 1)도 지워진다. 그 자리에 다른 데이터를 두지 말 것.
- MCU → PC 방향은 재전송이 없다. 프레임이 빠지면 PC 가 번호 불일치로 중단한다.
- 선로 속도의 한계 (8N1 = 10 bit/B): 115200 은 11.25 KiB/s (3 MB 에 4분 30초 이상), 921600 은 약 90 KiB/s (약 34초), 2 M 은 약 195 KiB/s.
  윈도우는 ACK 왕복 대기만 줄인다.
- `test_link_sim.py` 의 플래시는 대역이다. `spi_flash.c` 의 상태 머신은 `test_spi_flash.c` 가 HAL 대역으로 확인하지만, 실제 SPI·DMA·TIM3 타이밍과 칩 응답은 보드에서만 확인된다.
- 흑백 변환 중(`'0''9'` 전송 중)에는 다른 명령에 NACK 한다. 변환은 끝까지 가므로 끝난 뒤 다시 연결하면 된다.
