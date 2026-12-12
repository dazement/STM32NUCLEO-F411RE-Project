#!/usr/bin/env python3
"""PC <-> NUCLEO-F411RE BMP 파이프라인 (책 Ch7 프레임: STX payload ETX CHK).

  python3 bmp_link.py /dev/cu.usbmodemXXXX id                 # W25Q32 JEDEC ID (배선 확인)
  python3 bmp_link.py /dev/cu.usbmodemXXXX upload in.bmp      # PC -> UART -> MCU -> SPI -> 플래시 (--window 8)
  python3 bmp_link.py /dev/cu.usbmodemXXXX gray out.bmp       # 플래시 -> MCU 흑백 변환 -> UART -> PC
  python3 bmp_link.py /dev/cu.usbmodemXXXX run in.bmp --label w8 --window 8
                                                              # upload → gray → PC 기준값과 비교, 시간 기록
  python3 bmp_link.py test                                    # 보드 없이 자체 점검

run 결과는 pc/results/timings.csv 에 한 줄씩 쌓이고, 받은 흑백 BMP 는 pc/results/<이름>_gray.bmp.
run 은 흑백 결과와 함께 MCU 가 플래시에서 계산한 원본 CRC(STM32 CRC 장치)도 파일과 비교한다 (Flash CRC).

baud: 보드는 115200 으로 부팅한다. 모든 명령은 115200 으로 연결을 확인한 뒤 '0''7' 로 --baud(기본 921600)로
바꾸고, 끝나면 115200 으로 되돌린다. 2 Mbaud 등은 --over8 (USART oversampling 8) 로도 쓸 수 있다.
run --gray-baud: 업로드는 --baud 로, 끝나면 '0''7' 로 --gray-baud 로 바꿔 흑백을 받는다 (예: --baud 2000000 --gray-baud 1000000).
SPI: 보드는 6.25 MHz 로 부팅한다. --spi 6.25/12.5/25 를 '0''6' 으로 바꾸고 JEDEC ID 로 확인, 끝나면 6.25 로.

Windows 는 PORT 자리에 COM5 처럼 (장치 관리자 → 포트 → STLink Virtual COM Port).
pip3 install pyserial 필요 (test 는 불필요).
"""
import argparse
import array
import contextlib
import csv
import datetime
import io
import os
import sys
import tempfile
import time
import zlib

STX, ETX, ACK, NACK = 0x02, 0x03, 0x79, 0x1F
PAGE = 256
FLASH_BYTES = 4 << 20
BMP_HDR = 54
GRAY_HDR = 54 + 256 * 4
ROW_MAX = 6144                                       # 펌웨어 app.c 의 한 행 버퍼 크기
BOOT_BAUD = 115200                                   # 펌웨어 MX_USART2_UART_Init (부팅)
REVERT_S = 5.0                                       # 펌웨어 LINK_REVERT_MS: 조용하면 부팅 baud 로 돌아감
FLASH_BLOCK = 0x10000                                # 64 KB: 펌웨어가 블록 첫 페이지마다 블록 전체를 지움 → 시작 주소는 블록 정렬
SPI_DIV = {6.25: 8, 12.5: 4, 25.0: 2}                # SPI2 = PCLK1 50 MHz / div
BOOT_SPI = 6.25
JEDEC = b'\xef\x40\x16'                             # W25Q32
WINDOW_MAX = 64                                      # 펌웨어 RX 큐 32 KB 에 262 B 프레임 64 개(16.8 KB)는 넉넉히 들어감
RESULTS = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'results')
CSV_FIELDS = ['time', 'label', 'baud', 'gray_baud', 'spi', 'window', 'file', 'bytes', 'upload_s', 'retx', 'gray_s', 'total_s', 'flash_crc', 'result', 'note']


class LinkError(Exception):
    """통신 실패 (ACK 없음, NACK, 프레임 유실). run 은 잡아서 FAIL 로 기록한다."""


def frame(payload):
    return bytes([STX]) + payload + bytes([ETX, sum(payload) & 0xFF])


_CH_LEN = {ord('0'): 5, ord('9'): 4 + PAGE, ord('C'): 10}   # payload: '0''0' id[3] / '0''9' idxH idxL data[256] / '0''C' Crc[4] Len4[4]


def _frame_len(p):
    """p = STX 부터 읽은 바이트. 프레임 전체 길이 (STX ~ CHK), 모르는 머리면 0, 머리가 덜 왔으면 None."""
    if len(p) < 2:
        return None
    if p[1] in (ACK, NACK):
        return 1 + 2 + 2                             # STX code idx ETX CHK
    if p[1] != ord('0'):
        return 0
    if len(p) < 3:
        return None
    n = _CH_LEN.get(p[2])
    return n + 3 if n else 0


def read_frame(port, timeout):
    """MCU 가 보낸 다음 올바른 프레임의 payload. 시간 초과면 None.

    깨진 후보(머리/ETX/체크섬)는 STX 1 B 만 버리고 이미 읽은 바이트에서 다음 STX 를 다시 찾는다 (잘린 프레임 뒤에 붙은 프레임을 살림).
    읽은 바이트는 이 호출 안에서만 들고 있고(호출 사이 캐시 없음 → reset_input_buffer 가 그대로 정확), 지금 후보 길이까지만 읽는다.
    shortcut: 깨진 긴 후보('0''9' 263 B) 안에서 찾은 프레임 뒤에 이미 읽은 바이트가 남으면 버려진다 (그 다음 프레임 하나를 잃을 수 있음)"""
    end = time.monotonic() + timeout
    pending = bytearray()

    def fill(n):                                     # pending 이 n B 가 될 때까지 읽음. 시간 초과면 False
        while len(pending) < n:
            if time.monotonic() > end:
                return False
            pending.extend(port.read(n - len(pending)))
        return True

    while True:
        i = pending.find(STX)
        del pending[:i if i >= 0 else len(pending)]  # 다음 STX 앞(없으면 전부)은 버림
        if not pending:
            if not fill(1):
                return None
            continue
        n = _frame_len(pending)
        if n is None:                                # 머리 (code / '0' 채널) 가 덜 옴
            if not fill(len(pending) + 1):
                return None
            continue
        if n:
            if not fill(n):
                return None
            payload = bytes(pending[1:n - 2])
            if pending[n - 2] == ETX and pending[n - 1] == sum(payload) & 0xFF:
                return payload
        del pending[0]                               # 깨진 후보: STX 1 B 만 버리고 다시 찾음


def wait_ack(port, idx, timeout):
    end = time.monotonic() + timeout
    while (left := end - time.monotonic()) > 0:
        p = read_frame(port, left)
        if p is None:
            break
        if p[0] == NACK:
            raise LinkError(f'MCU NACK (idx {p[1]:#04x})')
        if p[0] == ACK and p[1] == idx:
            return True
        # 다른 번호 ACK = 재전송 때문에 늦게 온 중복 ACK → 무시
    return False


def send_until_ack(port, f, idx, tries=5, timeout=3.0):
    # 시작 프레임용 stop-and-wait. timeout 3 s > 64 KB 블록 지우기 최대 2 s
    for _ in range(tries):
        port.write(f)
        if wait_ack(port, idx, timeout):
            return
    raise LinkError(f'frame {idx}: ACK 없음')


def jedec_id(port, timeout=1.0):
    """'0''0' 응답의 JEDEC ID 3 B, 응답이 없으면 None."""
    port.reset_input_buffer()
    port.write(frame(b'00'))
    end = time.monotonic() + timeout
    while (left := end - time.monotonic()) > 0:
        p = read_frame(port, left)
        if p is None:
            return None
        if p[:2] == b'00':
            return p[2:]
    return None


def ident(port):
    i = jedec_id(port)
    if i is None:
        raise LinkError('JEDEC ID 응답 없음')
    print('JEDEC ID', i.hex(' '), '(W25Q32 OK)' if i == JEDEC else '(ef 40 16 이어야 함: 배선/전원/SPI 클럭 확인)')


def ping(port, timeout=0.5):
    """'0''0' 에 응답이 오면 True (ID 값은 안 봄). baud 가 맞는지 확인용."""
    return jedec_id(port, timeout) is not None


def set_spi(port, mhz):
    """'0''6' Div 로 SPI2 클럭을 바꾸고 JEDEC ID 로 배선이 그 클럭을 견디는지 확인한다."""
    if mhz not in SPI_DIV:
        raise LinkError(f'spi 는 {", ".join(f"{m:g}" for m in SPI_DIV)} MHz 중 하나')
    port.reset_input_buffer()
    port.write(frame(b'06' + bytes([SPI_DIV[mhz]])))
    try:
        if not wait_ack(port, ord('6'), 3.0):        # 블록 지우는 중이면 끝날 때까지(최대 2 s) 미뤄짐
            raise LinkError('ACK 없음')
    except LinkError as e:
        raise LinkError(f'SPI {mhz:g} MHz 거부 또는 응답 없음 ({e})')
    i = jedec_id(port)
    if i != JEDEC:
        raise LinkError(f'SPI {mhz:g} MHz 에서 JEDEC ID {i.hex(" ") if i else "없음"} (ef 40 16 이어야 함): 배선이 이 클럭을 못 견딤')


def set_baud(port, baud, over8=False):
    """지금 연결된 baud 에서 '0''7' Baud[4] Over8 을 보내 바꾸고, 새 baud 에서 응답을 확인한다."""
    port.reset_input_buffer()
    port.write(frame(b'07' + baud.to_bytes(4, 'big') + bytes([int(over8)])))
    try:
        if not wait_ack(port, ord('7'), 1.0):
            raise LinkError(f'baud {baud} 요청 ACK 없음')
    except LinkError as e:
        raise LinkError(f'baud {baud}{" over8" if over8 else ""} 거부 또는 응답 없음 ({e})')
    port.flush()
    port.baudrate = baud                             # MCU 는 ACK 를 다 보낸 뒤 바꾼다
    time.sleep(0.02)
    if not ping(port):
        raise LinkError(f'{baud} baud 에서 응답 없음 (보드는 {REVERT_S:.0f} s 뒤 {BOOT_BAUD} 로 돌아감)')


def connect(port, baud, over8=False, revert_s=REVERT_S, spi=BOOT_SPI):
    """보드와 baud 맞추고 SPI 클럭 설정. 지난 실행이 다른 baud 로 남겨 뒀으면 보드가 부팅 baud 로 돌아올 때까지 기다린다.
    SPI 클럭은 보드가 기억하므로(지난 실행이 25 MHz 로 남겼을 수 있음) 늘 보낸다."""
    port.baudrate = BOOT_BAUD
    if not ping(port):
        print(f'{BOOT_BAUD} 응답 없음: 보드가 다른 baud 에 남아 있으면 {revert_s:.0f} s 뒤 돌아옴, 기다림...')
        time.sleep(revert_s + 0.5)
        if not ping(port, 1.0):
            raise LinkError(f'{BOOT_BAUD} baud 에서 응답 없음 (배선/포트/펌웨어 확인, 보드 리셋)')
    if baud != BOOT_BAUD or over8:
        set_baud(port, baud, over8)
    set_spi(port, spi)


def disconnect(port):
    """보드를 부팅 상태(SPI 6.25 MHz, 115200)로 돌려놓는다 (다음 실행이 기다리지 않게).
    실패해도 baud 는 보드가 알아서 돌아가고, SPI 는 다음 connect 가 다시 정한다."""
    try:
        set_spi(port, BOOT_SPI)
    except LinkError:
        pass
    if port.baudrate != BOOT_BAUD:
        try:
            set_baud(port, BOOT_BAUD)
        except LinkError:
            pass


def upload(port, data, addr, window=8, timeout=3.0, tries=5):
    """data 를 플래시 addr 에 쓴다. (걸린 시간(초), 재전송한 프레임 수) 반환. 시간 = 시작 프레임 ~ 마지막 ACK.

    Go-Back-N: ACK 를 기다리지 않고 확인 안 된 프레임을 최대 window 개까지 보낸다. ACK idx 는 누적
    (idx 까지 다 받음). 가장 오래된 미확인 프레임(base)이 timeout 동안 확인 안 되면 base 부터 다시 보낸다.
    timeout 3 s > 64 KB 블록 지우기 최대 2 s (지우는 동안 MCU 는 ACK 를 미룬다).
    MCU 는 순서가 어긋난 프레임을 조용히 버리고, 마지막 ACK 는 모든 페이지가 플래시에 들어간 뒤 보낸다.
    window=1 이면 예전 stop-and-wait 와 같다.
    """
    if not data:
        raise LinkError('빈 파일은 업로드할 수 없음 (MCU 도 Size 0 을 NACK)')
    if addr % FLASH_BLOCK or addr + len(data) > FLASH_BYTES:
        raise LinkError('addr 는 64 KB 정렬(0x10000 배수), addr+파일크기 <= 4 MiB')
    if not 1 <= window <= WINDOW_MAX:
        raise LinkError(f'window 는 1..{WINDOW_MAX}')
    t = time.perf_counter()
    port.reset_input_buffer()
    # 책 Ch8 시작 프레임: '0''8' 0x20(SPI flash) 0x31(write) idx=0 Addr[4] Size[4]
    send_until_ack(port, frame(b'08' + bytes([0x20, 0x31, 0x00]) + addr.to_bytes(4, 'big') + len(data).to_bytes(4, 'big')),
                   0, tries=3, timeout=timeout)
    n = (len(data) + PAGE - 1) // PAGE

    def data_frame(k):                               # 데이터 프레임 번호는 1 부터, 255 다음 0
        return frame(b'08' + bytes([(k + 1) & 0xFF]) + data[k * PAGE:(k + 1) * PAGE].ljust(PAGE, b'\xff'))

    base = nxt = 0                                   # base = 가장 오래된 미확인 프레임, nxt = 다음에 보낼 프레임
    retx = sent_max = fails = 0
    deadline = None
    shown = -1
    while base < n:
        while nxt < n and nxt - base < window:
            port.write(data_frame(nxt))
            if nxt < sent_max:
                retx += 1
            nxt += 1
            sent_max = max(sent_max, nxt)
            if deadline is None:
                deadline = time.perf_counter() + timeout
        p = read_frame(port, max(0.0, deadline - time.perf_counter()))
        if p is None:                                # base 시간 초과 → base 부터 다시 (Go-Back-N)
            fails += 1
            if fails > tries:
                raise LinkError(f'frame {(base + 1) & 0xFF}: ACK 없음 ({tries} 번 재전송)')
            nxt, deadline = base, None
            continue
        if p[0] == NACK:
            raise LinkError(f'MCU NACK (idx {p[1]:#04x})')
        if p[0] != ACK:
            continue
        d = (p[1] - (base + 1)) & 0xFF               # 이 ACK 가 확인하는 base 이후 프레임 수 - 1
        if d < nxt - base:                           # 보낸 범위 안 = 새 확인. 밖이면 늦게 온 중복 ACK → 무시
            base += d + 1
            fails = 0
            deadline = time.perf_counter() + timeout if base < nxt else None
        if base >> 8 != shown or base == n:
            shown = base >> 8
            print(f'\r{base * PAGE >> 10} / {n * PAGE >> 10} KiB  {time.perf_counter() - t:.0f} s', end='', flush=True)
    print(f'\n업로드 완료 (마지막 ACK = 플래시 쓰기 끝, window {window}, 재전송 {retx})')
    return time.perf_counter() - t, retx


def gray_recv(port, addr, length=0):
    """플래시 addr 의 BMP 를 MCU 가 흑백으로 바꿔 보낸 바이트 (bfSize 만큼)와, 이어서 오는 원본 CRC.
    length = 업로드한 파일 크기 (0 = 픽셀 데이터 끝까지). 반환: (흑백 바이트, crc, CRC 범위 바이트 수)"""
    port.reset_input_buffer()
    port.write(frame(b'09' + addr.to_bytes(4, 'big') + length.to_bytes(4, 'big')))
    if not wait_ack(port, ord('9'), 2.0):
        raise LinkError('gray 요청 ACK 없음')
    buf, total, idx, t = bytearray(), None, 0, time.perf_counter()
    while total is None or len(buf) < total:
        p = read_frame(port, 2.0)
        if p is None:
            raise LinkError(f'frame {idx}: 시간 초과')
        if p[0] == NACK:
            raise LinkError('MCU NACK (플래시 읽기 오류)')
        if p[:2] != b'09':
            continue
        got = p[2] << 8 | p[3]
        if got != idx & 0xFFFF:
            # shortcut: MCU->PC 는 재전송 없음. 빠진 프레임이 실제로 생기면 PC 가 번호로 재요청하는 Ch 를 추가할 것
            raise LinkError(f'frame {got} != {idx} (프레임 유실)')
        buf += p[4:]
        idx += 1
        if total is None:
            total = int.from_bytes(buf[2:6], 'little')   # 첫 프레임 = 흑백 BMP 헤더의 bfSize
            # 체크섬이 우연히 맞은 깨진 헤더면 엉뚱한 크기를 기다리거나(최대 4 GiB) 잘라 저장하므로 바로 중단
            if buf[:2] != b'BM' or not GRAY_HDR <= total <= GRAY_HDR + FLASH_BYTES:
                raise LinkError(f'흑백 헤더가 이상함 (시작 {bytes(buf[:2])!r}, bfSize {total})')
        if idx % 256 == 0:
            print(f'\r{len(buf) >> 10} / {total >> 10} KiB  {time.perf_counter() - t:.0f} s', end='', flush=True)
    print()
    while True:                                      # 흑백 다음: '0''C' Crc[4] Len4[4]
        p = read_frame(port, 2.0)
        if p is None:
            raise LinkError('Flash CRC 프레임 없음')
        if p[0] == NACK:
            raise LinkError('MCU NACK (CRC 읽기 중 플래시 오류)')
        if p[:2] == b'0C':
            return bytes(buf[:total]), int.from_bytes(p[2:6], 'big'), int.from_bytes(p[6:10], 'big')


def gray(port, out, addr):
    data, crc, n = gray_recv(port, addr)
    open(out, 'wb').write(data)
    print(f'{out} 저장 ({len(data)} B), Flash CRC {crc:08x} (플래시 {addr:#x} 부터 {n} B)')


# ---------- Flash CRC: STM32 CRC 장치와 같은 계산 ----------
_REV8 = bytes(int(f'{i:08b}'[::-1], 2) for i in range(256))


def crc32_mpeg2(data):
    """CRC-32/MPEG-2: poly 0x04C11DB7, init 0xFFFFFFFF, 반사 없음, xorout 없음.
    zlib.crc32(반사형) 에 비트 뒤집은 바이트를 넣고 결과를 뒤집으면 같다 (빠름)."""
    r = zlib.crc32(data.translate(_REV8)) ^ 0xFFFFFFFF
    return int(f'{r:032b}'[::-1], 2)


def stm32_crc(data):
    """STM32F4 CRC 장치: 32 비트 워드를 MSB 먼저. 메모리 워드는 리틀엔디언이라 4 B 마다 뒤집어 MPEG-2."""
    assert len(data) % 4 == 0
    a = array.array('I', data) if array.array('I').itemsize == 4 else array.array('L', data)
    a.byteswap()
    return crc32_mpeg2(a.tobytes())


def flash_crc(file_bytes):
    """업로드한 파일에 대해 MCU 가 보내야 할 CRC: 4 의 배수로 올리고 그 사이는 0xFF (업로드가 마지막 페이지를 0xFF 로 채움)."""
    pad = -len(file_bytes) % 4
    return stm32_crc(file_bytes + b'\xff' * pad), len(file_bytes) + pad


# ---------- 검증: 펌웨어 bmp_gray.c 와 같은 계산을 PC 에서 ----------
def bmp_info(h):
    """bmp_gray.c Bmp_Parse 와 같은 검사. (w, h, rows, off, strideIn, strideOut)"""
    if len(h) < BMP_HDR:
        raise ValueError('BMP 헤더(54 B)보다 짧음')
    u32 = lambda o: int.from_bytes(h[o:o + 4], 'little')
    w = int.from_bytes(h[18:22], 'little', signed=True)
    ht = int.from_bytes(h[22:26], 'little', signed=True)
    if h[:2] != b'BM' or u32(14) < 40 or h[28] | h[29] << 8 != 24 or u32(30) != 0:
        raise ValueError('24-bit 무압축 BMP 만 지원')
    if not 0 < w <= 0xFFFF or ht == 0 or abs(ht) > 0xFFFF or u32(10) < BMP_HDR:
        raise ValueError('폭/높이/오프셋 범위 밖')
    return w, ht, abs(ht), u32(10), (w * 3 + 3) & ~3, (w + 3) & ~3


def gray_reference(bmp):
    """MCU 가 보내야 할 흑백 BMP: Bmp_GrayHeader + 행마다 Bmp_GrayRow."""
    w, ht, rows, off, si, so = bmp_info(bmp)
    if off + si * rows > len(bmp):
        raise ValueError('파일이 헤더에 적힌 픽셀 데이터보다 짧음')
    img = so * rows
    h = bytearray(GRAY_HDR)
    h[0:2] = b'BM'
    h[2:6] = (GRAY_HDR + img).to_bytes(4, 'little')          # bfSize
    h[10:14] = GRAY_HDR.to_bytes(4, 'little')                # bfOffBits
    h[14:18] = (40).to_bytes(4, 'little')
    h[18:22] = w.to_bytes(4, 'little')
    h[22:26] = ht.to_bytes(4, 'little', signed=True)         # 원본 높이 부호 유지
    h[26], h[28] = 1, 8
    h[34:38] = img.to_bytes(4, 'little')
    h[46:50] = (256).to_bytes(4, 'little')
    for i in range(256):
        h[54 + 4 * i:57 + 4 * i] = bytes([i, i, i])
    out, pad = bytearray(h), bytes(so - w)
    for r in range(rows):
        s = bmp[off + r * si:off + r * si + 3 * w]           # B, G, R
        out += bytes((29 * s[i] + 150 * s[i + 1] + 77 * s[i + 2] + 128) >> 8 for i in range(0, 3 * w, 3))
        out += pad
    return bytes(out)


def compare(got, ref):
    """(같은가, 설명)."""
    if got == ref:
        return True, ''
    n = min(len(got), len(ref))
    diff = [i for i in range(n) if got[i] != ref[i]]
    note = f'길이 {len(got)} != {len(ref)}; ' if len(got) != len(ref) else ''
    if diff:
        note += f'{len(diff)} B 다름, 첫 위치 {diff[0]} (받음 {got[diff[0]]} / 기대 {ref[diff[0]]})'
    return False, note.rstrip('; ')


def log_csv(path, row):
    os.makedirs(os.path.dirname(path) or '.', exist_ok=True)
    new = not os.path.exists(path)
    if not new:
        with open(path, newline='', encoding='utf-8') as f:
            head = next(csv.reader(f), None)
        if head != CSV_FIELDS:
            raise ValueError(f'{path} 의 열이 다름 (예전 형식). 이름을 바꿔 두고 다시 실행')
    with open(path, 'a', newline='', encoding='utf-8') as f:
        w = csv.writer(f)
        if new:
            w.writerow(CSV_FIELDS)
        w.writerow(row)


def run(port, path, addr, baud, label, out, csv_path, window=8, timeout=3.0, spi=BOOT_SPI, gray_baud=None):
    """upload → gray → 비교. 구간 시간을 출력하고 csv 에 한 줄 추가. PASS 면 True.
    gray_baud 를 주면 업로드가 끝난 뒤 '0''7' 로 그 baud(OVER16)로 바꿔 흑백을 받는다.
    전환 시간(ACK + 새 baud 확인)은 upload/gray 어느 쪽에도 넣지 않고 total 에만 들어간다."""
    gray_baud = gray_baud or baud
    data = open(path, 'rb').read()
    ref = gray_reference(data)                       # 몇 분짜리 업로드 전에 입력부터 확인
    si = bmp_info(data)[4]
    if si > ROW_MAX:
        raise ValueError(f'한 행 {si} B > 펌웨어 한도 {ROW_MAX} B (폭 2048 px)')
    want_crc, want_n = flash_crc(data)
    t_up = t_gray = retx = None
    ok, note, crc_res, crc_note = False, '', '-', ''
    t0 = time.perf_counter()
    try:
        t_up, retx = upload(port, data, addr, window, timeout)
        if gray_baud != port.baudrate:
            set_baud(port, gray_baud)
        t = time.perf_counter()
        got, crc, n = gray_recv(port, addr, len(data))
        t_gray = time.perf_counter() - t
        open(out, 'wb').write(got)
        ok, note = compare(got, ref)
        crc_ok = crc == want_crc and n == want_n
        crc_res = 'PASS' if crc_ok else 'FAIL'
        crc_note = f'MCU {crc:08x} / PC {want_crc:08x}, {n} B' + ('' if n == want_n else f' (기대 {want_n} B)')
        if not crc_ok:
            note = (note + '; ' if note else '') + f'Flash CRC 다름 ({crc_note})'
        ok = ok and crc_ok
    except LinkError as e:
        note = str(e)
    total = time.perf_counter() - t0
    result = 'PASS' if ok else 'FAIL'

    fmt = lambda v: '-' if v is None else f'{v:.2f}'
    rate = lambda n, v: '' if not v else f'  ({n / 1024 / v:.2f} KiB/s)'
    bauds = f'{baud}' if gray_baud == baud else f'upload {baud} / gray {gray_baud}'
    print(f'--- {label} @ {bauds} baud, SPI {spi:g} MHz, window {window}, {os.path.basename(path)} {len(data)} B ---')
    print(f'upload : {fmt(t_up)} s{rate(len(data), t_up)}' + ('' if retx is None else f'  재전송 {retx}'))
    print(f'gray   : {fmt(t_gray)} s{rate(len(ref), t_gray)}')
    print(f'total  : {total:.2f} s')
    print(f'flash  : CRC {crc_res}' + (f'  ({crc_note})' if crc_note else ''))
    print(f'result : {result}' + (f'  {note}' if note else f'  ({out} == PC 기준값, {len(ref)} B)'))
    log_csv(csv_path, [datetime.datetime.now().isoformat(timespec='seconds'), label, baud, gray_baud, f'{spi:g}', window, os.path.basename(path),
                       len(data), fmt(t_up), '-' if retx is None else retx, fmt(t_gray), f'{total:.2f}', crc_res, result, note])
    print(f'기록: {csv_path}')
    return ok


def selftest():
    assert frame(b'00') == bytes([0x02, 0x30, 0x30, 0x03, 0x60])
    assert len(frame(b'08' + bytes(3) + bytes(8))) == 16 and len(frame(b'08' + bytes(1 + PAGE))) == 262
    bad = bytearray(frame(bytes([ACK, 6])))
    bad[-1] ^= 0xFF                                  # 체크섬 깨진 ACK 는 건너뛰어야 함
    g = frame(b'09\x00\x00' + bytes(range(256)))
    s = io.BytesIO(b'\x55' + frame(bytes([ACK, 5])) + bytes(bad) + frame(b'00\xef\x40\x16') + g)
    assert read_frame(s, 0.05) == bytes([ACK, 5])
    assert read_frame(s, 0.05) == b'00\xef\x40\x16'
    assert read_frame(s, 0.05) == g[1:-2]
    assert read_frame(s, 0.05) is None
    s = io.BytesIO(frame(bytes([ACK, 7])) + frame(bytes([ACK, 8])))
    assert wait_ack(s, 8, 0.05)                      # 늦게 온 중복 ACK(7) 무시
    try:
        wait_ack(io.BytesIO(frame(bytes([NACK, 9]))), 9, 0.05)
        assert False, 'NACK 는 중단해야 함'
    except LinkError:
        pass

    # read_frame 다시 맞춤: 깨진 후보는 STX 1 B 만 버리고 이미 읽은 바이트에서 다음 STX 를 찾는다.
    # 잘린 ACK 바로 뒤 ACK / 모르는 채널 바이트가 STX / 잘린 '0''9'(263 B 후보) 안의 ACK. 후보 길이까지만 읽으므로 그 뒤 프레임은 다음 호출이 받는다
    ack = lambda i: frame(bytes([ACK, i]))
    s = io.BytesIO(ack(5)[:2] + ack(5) + b'\x02\x30' + ack(6) + g[:100] + ack(9) + bytes(200) + ack(10))
    assert [read_frame(s, 0.05) for _ in range(5)] == [bytes([ACK, 5]), bytes([ACK, 6]), bytes([ACK, 9]), bytes([ACK, 10]), None]

    # gray_recv: 첫 프레임이 'BM' 이 아니거나 bfSize 가 GRAY_HDR ~ GRAY_HDR + 4 MiB 밖이면 바로 LinkError (엉뚱한 크기를 기다리지 않음)
    class Script(io.BytesIO):                        # 미리 적어 둔 MCU 응답을 읽어 주는 포트. 보낸 요청은 버림
        def write(self, b):
            return len(b)

        def reset_input_buffer(self):
            pass
    hdr = gray_reference(make_bmp(3, 2, bytes(18)))[:PAGE]
    for bad in (b'XX' + hdr[2:], hdr[:2] + (GRAY_HDR - 1).to_bytes(4, 'little') + hdr[6:],
                hdr[:2] + (GRAY_HDR + FLASH_BYTES + 1).to_bytes(4, 'little') + hdr[6:]):
        try:
            gray_recv(Script(frame(bytes([ACK, ord('9')])) + frame(b'09\x00\x00' + bad)), 0)
            assert False, '깨진 흑백 헤더는 거부해야 함'
        except LinkError as e:
            assert '흑백 헤더' in str(e), e
    # upload: 빈 데이터는 보내기 전에 거부
    f = FakeMcu()
    try:
        upload(f, b'', 0)
        assert False, '빈 데이터는 거부해야 함'
    except LinkError as e:
        assert '빈 파일' in str(e) and f.dl is None, e

    # CRC: CRC-32/MPEG-2 확인값, STM32 CRC 장치에 워드 0x12345678 하나 → 0xDF8A8A2B (ST 예제 값)
    assert crc32_mpeg2(b'123456789') == 0x0376E6E7
    assert stm32_crc((0x12345678).to_bytes(4, 'little')) == 0xDF8A8A2B
    assert flash_crc(b'\x01\x02\x03\x04\x05') == (stm32_crc(b'\x01\x02\x03\x04\x05\xff\xff\xff'), 8)

    # 흑백 기준값: test_bmp_gray.c 와 같은 픽셀 (흰색, 빨강, 파랑) → 255, 77, 29 + 패딩 0
    b = make_bmp(3, -2, bytes([255, 255, 255, 0, 0, 255, 255, 0, 0]) * 2)
    g = gray_reference(b)
    assert len(g) == GRAY_HDR + 8 and g[2:6] == (GRAY_HDR + 8).to_bytes(4, 'little')
    assert int.from_bytes(g[22:26], 'little', signed=True) == -2 and g[54 + 4 * 200:58 + 4 * 200] == bytes([200, 200, 200, 0])
    assert g[GRAY_HDR:GRAY_HDR + 4] == bytes([255, 77, 29, 0])
    for bad in (b[:28] + b'\x20' + b[29:], b[:30] + b'\x01' + b[31:], b[:-1]):   # 32-bit, RLE, 잘린 파일
        try:
            gray_reference(bad)
            assert False, '거부해야 함'
        except ValueError:
            pass
    assert compare(b'abc', b'abc') == (True, '')
    assert compare(b'abX', b'abc')[1].startswith('1 B 다름, 첫 위치 2')

    # run 전체를 가짜 MCU 로: 패딩 있는 폭 5, 여러 페이지(>256 B), bottom-up
    px = bytes((i * 37) & 0xFF for i in range(41 * 7 * 3))
    with tempfile.TemporaryDirectory() as d:
        src, out, log = os.path.join(d, 'in.bmp'), os.path.join(d, 'out.bmp'), os.path.join(d, 't.csv')
        open(src, 'wb').write(make_bmp(41, 7, px))
        with contextlib.redirect_stdout(io.StringIO()):
            assert run(FakeMcu(), src, 0, 115200, 'ok', out, log)
            assert not run(FakeMcu(corrupt=True), src, 0, 115200, 'bad', out, log)
            assert not run(FakeMcu(nack=True), src, 0, 115200, 'nack', out, log)
            assert not run(FakeMcu(crc_bad=True), src, 0, 115200, 'crc', out, log)
            f = FakeMcu(baudrate=2000000)                # 업로드 2 Mbaud → '0''7' → 흑백 1 Mbaud
            assert run(f, src, 0, 2000000, 'split', out, log, gray_baud=1000000)
            assert f.bauds == [1000000] and f.baudrate == 1000000 and f.gray_baud == 1000000
            f = FakeMcu(baudrate=2000000, baud_nack=True)   # 전환 거부 → 흑백 받지 않고 FAIL
            assert not run(f, src, 0, 2000000, 'splitnack', out, log, gray_baud=1000000)
            assert f.gray_baud is None and f.baudrate == 2000000
        assert open(out, 'rb').read() == gray_reference(make_bmp(41, 7, px))   # 마지막(crc_bad)은 흑백은 맞음
        rows = list(csv.reader(open(log, encoding='utf-8')))
        c = {k: i for i, k in enumerate(CSV_FIELDS)}
        assert rows[0] == CSV_FIELDS and [r[1] for r in rows[1:]] == ['ok', 'bad', 'nack', 'crc', 'split', 'splitnack']
        assert [r[c['result']] for r in rows[1:]] == ['PASS', 'FAIL', 'FAIL', 'FAIL', 'PASS', 'FAIL'] and rows[3][c['note']].startswith('MCU NACK')
        assert [r[c['flash_crc']] for r in rows[1:]] == ['PASS', 'PASS', '-', 'FAIL', 'PASS', '-'] and 'Flash CRC' in rows[4][c['note']]
        assert rows[1][c['gray_s']] != '-' and rows[3][c['gray_s']] == '-' and rows[1][c['window']] == '8'
        assert rows[1][c['retx']] == '0' and rows[1][c['spi']] == '6.25'
        assert rows[1][c['baud']] == rows[1][c['gray_baud']] == '115200'
        assert rows[5][c['baud']] == '2000000' and rows[5][c['gray_baud']] == '1000000' and rows[5][c['gray_s']] != '-'
        assert rows[6][c['upload_s']] != '-' and rows[6][c['gray_s']] == '-' and 'baud 1000000' in rows[6][c['note']]
    print('self-test OK')


def make_bmp(w, h, px, gap=b'', tail=b''):
    """24-bit BMP. px = 행마다 B,G,R * w (패딩 없이), 행 순서는 파일 순서.
    gap = 헤더 54 B 와 픽셀 사이 바이트 (bfOffBits 가 그만큼 커짐), tail = 픽셀 뒤 남는 바이트."""
    si = (w * 3 + 3) & ~3
    rows = b''.join(px[r * 3 * w:(r + 1) * 3 * w].ljust(si, b'\0') for r in range(abs(h)))
    hdr = bytearray(BMP_HDR)
    hdr[0:2] = b'BM'
    hdr[2:6] = (BMP_HDR + len(gap) + len(rows) + len(tail)).to_bytes(4, 'little')
    hdr[10:14] = (BMP_HDR + len(gap)).to_bytes(4, 'little')
    hdr[14:18] = (40).to_bytes(4, 'little')
    hdr[18:22] = w.to_bytes(4, 'little')
    hdr[22:26] = h.to_bytes(4, 'little', signed=True)
    hdr[26], hdr[28] = 1, 24
    return bytes(hdr) + gap + rows + tail


class FakeMcu:
    """펌웨어 프로토콜(Ch8 업로드, Ch9 흑백)을 흉내 내는 가짜 포트. 변환은 gray_reference 로 하므로
    통신/시간/CSV 경로를 확인하는 용도. corrupt 는 픽셀 1 B 를 틀리게, nack 은 gray 요청을 거부, crc_bad 는 CRC 를 틀리게.
    '0''7' baud 전환은 요청을 bauds 에 적고 ACK (baud_nack 이면 NACK), '0''0' 은 JEDEC ID.
    gray_baud = '0''9' 를 받았을 때의 PC 쪽 baudrate (전환 뒤에 흑백을 요청했는지 확인용)."""

    def __init__(self, corrupt=False, nack=False, crc_bad=False, baudrate=115200, baud_nack=False):
        self.flash, self.rx, self.dl = bytearray(b'\xff' * 0x10000), bytearray(), None
        self.corrupt, self.nack, self.crc_bad = corrupt, nack, crc_bad
        self.baudrate, self.baud_nack, self.bauds, self.gray_baud = baudrate, baud_nack, [], None

    def flush(self):
        pass

    def reset_input_buffer(self):
        self.rx.clear()

    def read(self, n):
        b = bytes(self.rx[:n])
        del self.rx[:n]
        return b

    def write(self, f):
        p = f[1:-2]
        assert f[0] == STX and f[-2] == ETX and f[-1] == sum(p) & 0xFF
        if p[:2] == b'08' and self.dl is None:                       # 시작: 0x20 0x31 0x00 Addr[4] Size[4]
            self.addr, self.left, self.dl = int.from_bytes(p[5:9], 'big'), int.from_bytes(p[9:13], 'big'), 0
            self.rx += frame(bytes([ACK, 0]))
        elif p[:2] == b'08':                                         # 데이터: idx data[256]
            if p[2] != (self.dl + 1) & 0xFF:                         # Go-Back-N: 순서 어긋남 → 조용히 버림
                if p[2] == self.dl:
                    self.rx += frame(bytes([ACK, p[2]]))
                return
            self.flash[self.addr:self.addr + PAGE] = p[3:]
            self.addr, self.left, self.dl = self.addr + PAGE, self.left - min(self.left, PAGE), p[2]
            self.rx += frame(bytes([ACK, p[2]]))
            if self.left == 0:
                self.dl = None
        elif p[:2] == b'07':                                         # baud 전환: Baud[4] Over8
            self.bauds.append(int.from_bytes(p[2:6], 'big'))
            self.rx += frame(bytes([NACK if self.baud_nack else ACK, ord('7')]))
        elif p[:2] == b'00':
            self.rx += frame(b'00' + JEDEC)
        elif p[:2] == b'09':
            self.gray_baud = self.baudrate
            if self.nack:
                self.rx += frame(bytes([NACK, ord('9')]))
                return
            a = int.from_bytes(p[2:6], 'big')
            _, _, rows, off, si, _ = bmp_info(self.flash[a:a + BMP_HDR])
            g = bytearray(gray_reference(bytes(self.flash[a:a + off + si * rows])))
            if self.corrupt:
                g[GRAY_HDR] ^= 1
            self.rx += frame(bytes([ACK, ord('9')]))
            for k in range(0, len(g), PAGE):
                self.rx += frame(b'09' + (k // PAGE).to_bytes(2, 'big') + bytes(g[k:k + PAGE]).ljust(PAGE, b'\0'))
            n4 = (int.from_bytes(p[6:10], 'big') + 3) & ~3
            crc = stm32_crc(bytes(self.flash[a:a + n4])) ^ int(self.crc_bad)
            self.rx += frame(b'0C' + crc.to_bytes(4, 'big') + n4.to_bytes(4, 'big'))


def command(a, port):
    if a.cmd == 'id':
        ident(port)
    elif a.cmd == 'upload':
        upload(port, open(a.file, 'rb').read(), a.addr, a.window)
    elif a.cmd == 'gray':
        gray(port, a.file, a.addr)
    else:
        stem = os.path.splitext(os.path.basename(a.file))[0]
        out = a.out or os.path.join(RESULTS, stem + '_gray.bmp')
        os.makedirs(os.path.dirname(out) or '.', exist_ok=True)
        if not run(port, a.file, a.addr, a.baud, a.label or stem, out, a.csv, a.window, spi=a.spi, gray_baud=a.gray_baud):
            sys.exit(1)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('port', help='예: /dev/cu.usbmodem1103, COM5, 또는 test')
    ap.add_argument('cmd', nargs='?', choices=['id', 'upload', 'gray', 'run'])
    ap.add_argument('file', nargs='?')
    ap.add_argument('--addr', type=lambda s: int(s, 0), default=0, help='플래시 시작 주소, 64 KB 정렬 (예: 0x10000)')
    ap.add_argument('--baud', type=int, default=921600, help=f'연결 뒤 바꿀 baud (부팅은 {BOOT_BAUD})')
    ap.add_argument('--over8', action='store_true', help='USART oversampling 8 (예: 2000000)')
    ap.add_argument('--gray-baud', type=int, help='run: 업로드 뒤 이 baud(OVER16)로 바꿔 흑백 수신 (기본: --baud 그대로)')
    ap.add_argument('--spi', type=float, default=BOOT_SPI, choices=sorted(SPI_DIV), help='SPI2 클럭 MHz (부팅 6.25)')
    ap.add_argument('--window', type=int, default=8, help=f'upload/run: ACK 없이 보낼 최대 프레임 수 (1..{WINDOW_MAX}, 1 = stop-and-wait)')
    ap.add_argument('--label', help='run: csv 에 남길 이름 (기본: 파일 이름)')
    ap.add_argument('--out', help='run: 받은 흑백 BMP 경로 (기본: pc/results/<이름>_gray.bmp)')
    ap.add_argument('--csv', default=os.path.join(RESULTS, 'timings.csv'), help='run: 기록 파일')
    a = ap.parse_args()
    if a.port == 'test':
        return selftest()
    if not a.cmd or (a.cmd != 'id' and not a.file):
        ap.error('cmd 와 file 이 필요')
    import serial                                    # test 는 pyserial 없이 돌도록 여기서 import
    try:
        with serial.Serial(a.port, BOOT_BAUD, timeout=0.05) as port:
            try:
                connect(port, a.baud, a.over8, spi=a.spi)
                command(a, port)
            finally:
                disconnect(port)
    except (LinkError, ValueError) as e:
        sys.exit(str(e))


if __name__ == '__main__':
    main()
