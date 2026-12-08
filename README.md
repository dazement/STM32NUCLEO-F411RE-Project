# NUCLEO-F411RE BMP 파이프라인

PC 에서 24-bit BMP 를 UART 로 보내 W25Q32 SPI 플래시에 저장하고, MCU 가 플래시에서 다시 읽어 8-bit 흑백 BMP 로 바꿔 PC 로 돌려보내는 프로젝트.

```
PC ──UART(115200)──▶ MCU ──SPI──▶ W25Q32 (4 MiB)
PC ◀──UART────────── MCU ◀──SPI── (행 단위 읽기 → 흑백 변환)
```

## 하드웨어

| 항목 | 설정 |
|---|---|
| 보드 | NUCLEO-F411RE, SYSCLK 100 MHz (ST-LINK 8 MHz HSE bypass → PLL), APB1 50 MHz |
| 플래시 | Winbond W25Q32 (JEDEC ID `EF 40 16`) |
| SPI | SPI2 master, mode 3 (CPOL=1, CPHA=2nd edge), 6.25 MHz |
| UART | USART2 115200 8N1, ST-LINK 가상 COM 포트 (PA2 TX / PA3 RX) |
| 타이머 | TIM3, 1 µs 틱 (플래시 쓰기 완료 대기용) |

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
  main.c         CubeMX 초기화와 메인 루프 (Link_TxPump → Link_RxParse → App_Poll → __WFI)
  uart_link.c    UART 링크: RX DMA → 원형 큐, 프레임 해석(STX/ETX/CHK, 시간 초과), TX 핑퐁, ACK/NACK
  app.c          채널 0/8/9 상태 머신 (JEDEC ID, 업로드, 흑백 변환). App_* 훅으로 프레임을 받음
  spi_flash.c    W25Q32 드라이버 (인터럽트로 진행하는 논블로킹 상태 머신)
  bmp_gray.c     BMP 헤더 검사, 흑백 헤더 생성, 행 단위 변환 (HAL 없음)
pc/
  bmp_link.py    PC 쪽 명령 (id / upload / gray / run / test)
  test_bmp_gray.c  bmp_gray.c 호스트 단위 테스트
  test_gray_match.py + gray_file.c   bmp_gray.c == run 의 PC 기준값 확인
  test_link_sim.py + sim/            실제 uart_link.c/app.c 를 PC 에서 돌려 손실·지연 속 프로토콜 확인
FinalProject.ioc   STM32CubeMX 설정
```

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
python3 pc/bmp_link.py /dev/cu.usbmodemXXXX run in.bmp --label 115200-1   # 측정·검증
```

`run` 은 upload → gray 를 이어서 하고 다음을 한다.
- 업로드, 흑백 수신, 전체 걸린 시간과 KiB/s 출력
- 받은 흑백 BMP 를 PC 에서 같은 식(`bmp_gray.c` 와 같은 계산)으로 만든 기준값과 바이트 단위로 비교 → PASS / FAIL
- `pc/results/timings.csv` 에 `time, label, baud, file, bytes, upload_s, gray_s, total_s, result, note` 한 줄 추가 (통신 실패도 FAIL 로 기록)
- 받은 파일은 `pc/results/<이름>_gray.bmp` (`--out` 으로 변경)

- Windows 는 포트 자리에 `COM5` 처럼 쓴다 (장치 관리자 → 포트 → STLink Virtual COM Port).
- `--addr 0x1000` 으로 플래시 시작 주소를 바꿀 수 있다 (4 KB 정렬). 기본값 0.
- `--baud` 로 보드레이트를 바꿀 수 있다. 펌웨어의 USART2 설정과 같아야 한다.

### 보드 없이 점검
```bash
python3 pc/bmp_link.py test
```

```bash
cd pc && clang -I../Core/Inc test_bmp_gray.c ../Core/Src/bmp_gray.c -o /tmp/t && /tmp/t
```

```bash
python3 pc/test_gray_match.py   # 펌웨어 bmp_gray.c 와 run 의 PC 기준값이 같은 바이트인지 (BMP 49개)
python3 pc/test_link_sim.py     # 업로드 Go-Back-N: 프레임 손실/깨짐/지연을 넣고 플래시 내용 확인 (약 1.5분)
```

`test_link_sim.py` 는 `Core/Src/uart_link.c`, `app.c`, `bmp_gray.c` 를 `pc/sim/` 의 HAL·플래시 대역과 함께
PC 용 라이브러리로 빌드한다. 플래시 대역은 NOR 처럼 동작하고(지우지 않고 쓰면 값이 틀림) 쓰기·지우기 시간을 흉내 낸다.

## 통신 규약

프레임: `STX(0x02) payload ETX(0x03) CHK`. CHK 는 payload 바이트 합의 하위 8비트.

| 채널 | PC → MCU | MCU → PC |
|---|---|---|
| `'0''0'` JEDEC ID | `'0' '0'` | `'0' '0' id[3]` |
| `'0''8'` 시작 | `'0' '8' 0x20 0x31 0x00 Addr[4] Size[4]` | ACK 0 |
| `'0''8'` 데이터 | `'0' '8' idx data[256]` (idx 는 1 부터, 255 다음 0) | ACK idx (누적: idx 까지 다 받음) |
| `'0''9'` 흑백 요청 | `'0' '9' Addr[4]` | ACK `'9'`, 이어서 `'0' '9' idxH idxL data[256]` 반복 |

- ACK = `0x79 idx`, NACK = `0x1F idx`. 주소와 크기는 빅엔디언.
- 흑백 데이터의 첫 프레임은 흑백 BMP 헤더로 시작한다. PC 는 헤더의 `bfSize` 만큼만 저장하고, 마지막 프레임의 남는 자리(0)는 버린다.

## 동작 방식

### 업로드 (PC → 플래시)
- **슬라이딩 윈도우 (Go-Back-N)**: PC 는 ACK 를 기다리지 않고 확인 안 된 프레임을 최대 W 개(`--window`, 기본 8, 1~32)까지 보낸다.
  ACK 는 누적이라 ACK idx 를 받으면 idx 까지 확인된 것으로 본다.
  가장 오래된 미확인 프레임이 2초 안에 확인 안 되면 그 프레임부터 다시 보내고, 진전 없이 5번 넘게 그러면 중단한다.
  `--window 1` 은 예전 Stop-and-Wait 와 같다. 시작 프레임은 늘 Stop-and-Wait.
- MCU 는 기다리는 번호(직전 번호 + 1)가 아닌 프레임을 **응답 없이 버린다** (앞 프레임이 빠졌거나 재전송된 옛 프레임). 체크섬이 틀린 프레임도 마찬가지.
- 직전에 받은 번호가 다시 오면 쓰지 않고 ACK 만 다시 보낸다 (ACK 가 사라진 경우).
- **조기 ACK**: 페이지 버퍼가 16개 링이라, 받은 256 B 를 빈 버퍼에 복사하자마자 ACK 를 보낸다. 섹터를 지우는 동안에도 윈도우만큼 받아 둔다. 링이 가득 차면 프레임을 RX 큐에 둔 채 ACK 를 미룬다.
- **마지막 ACK 만은 모든 페이지가 플래시에 들어간 뒤** 보낸다. 따라서 PC 가 마지막 ACK 를 받으면 저장이 끝난 것이다.
- 업로드가 끝난 뒤에도 마지막 번호를 기억해서, 마지막 ACK 가 사라져 PC 가 마지막 프레임을 다시 보내면 ACK 만 다시 보낸다.
  이를 위해 링크 계층이 프레임 앞 6 B 를 보고 길이를 정한다 (마지막 프레임 중복 262 B / 새 시작 프레임 16 B).

### 플래시 드라이버
- 모든 함수는 전송을 시작만 하고 바로 돌아온다. 다음 단계는 SPI 완료 콜백과 TIM3 인터럽트가 이어서 진행한다.
  `WREN → 섹터 지우기 → WIP 대기 → WREN → 페이지 쓰기 → WIP 대기`
- 4 KB 섹터의 첫 페이지를 쓸 때만 그 섹터를 지운다. 섹터 시작부터 순서대로 쓰는 업로드에 맞춘 방식이다.
- **WIP 지연 폴링**: 데이터시트의 typical 시간만큼 먼저 기다렸다가 상태 레지스터를 읽기 시작한다.

  | 작업 | 첫 확인 | 이후 간격 | 실패 판정 |
  |---|---|---|---|
  | 페이지 쓰기 | 400 µs | 100 µs | 200회 (약 20 ms) |
  | 섹터 지우기 | 40 ms | 5 ms | 200회 (약 1 s) |

- 1~4 B 명령은 인터럽트 전송, 260 B 페이지와 읽기는 DMA 전송.

### 흑백 변환 (플래시 → PC)
- 행 버퍼 2개를 번갈아 쓴다. 다음 행을 플래시에서 읽는 동안 현재 행을 변환한다.
- 변환은 같은 버퍼 안에서 한다: `Y = (29·B + 150·G + 77·R + 128) >> 8` (77+150+29 = 256 이라 흰색 = 255).
- 출력은 8-bit BMP: 헤더 54 B + 256색 회색 팔레트 1024 B. 원본 높이 부호를 그대로 써서 top-down 이미지도 행 순서가 유지된다.
- 변환 결과는 8 KB 큐에 모았다가 256 B 프레임으로 잘라 보낸다.

### UART
- 수신: `HAL_UARTEx_ReceiveToIdle_DMA` 를 512 B circular 로 건다. HT / TC / IDLE 이벤트마다 새 바이트를 16 KB 원형 큐로 옮긴다 (윈도우 32 프레임 = 8.4 KB).
- 송신: 264 B 버퍼 2개 핑퐁. 하나를 DMA 가 보내는 동안 다른 하나를 채운다.
- UART 오류(ORE/FE/NE)로 수신이 멈추면 다시 시작한다. 잃은 바이트는 PC 재전송으로 복구된다.
- 프레임이 200 ms 넘게 끊기면 큐를 비우고 진행 중인 업로드를 취소한다.

### 메인 루프
할 일이 없으면 `__WFI()` 로 다음 인터럽트까지 잔다.

## 지원 범위와 제한

- 입력: 24-bit 무압축 BMP 만. 폭 1~65535, 높이 ±65535, 플래시 범위 안에 있어야 한다. 아니면 NACK.
- 한 행 최대 6144 B (폭 2048 px).
- 이미지 크기 ≤ 4 MiB − 시작 주소.
- MCU → PC 방향은 재전송이 없다. 프레임이 빠지면 PC 가 번호 불일치로 중단한다.
- 115200 baud 자체가 약 11.2 KiB/s 라 3 MB 업로드는 윈도우를 써도 4분 30초 이상 걸린다. 윈도우는 ACK 왕복 대기만 줄인다.
- 프레임의 일부 바이트만 사라지고(길이가 줄고) 그 뒤로 오는 바이트가 없으면, MCU 가 200 ms 뒤 끊긴 프레임으로 보고 업로드를 취소한다.
  이후 PC 재전송은 받아들여지지 않아 업로드가 실패한다 (예전 Stop-and-Wait 와 같음). `test_link_sim.py` 는 프레임 단위 손실·깨짐·지연만 넣는다.
