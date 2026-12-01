#!/usr/bin/env python3
"""PC <-> NUCLEO-F411RE BMP 파이프라인 (책 Ch7 프레임: STX payload ETX CHK).

  python3 bmp_link.py /dev/cu.usbmodemXXXX id                 # W25Q32 JEDEC ID (배선 확인)
  python3 bmp_link.py /dev/cu.usbmodemXXXX upload in.bmp      # PC -> UART -> MCU -> SPI -> 플래시
  python3 bmp_link.py /dev/cu.usbmodemXXXX gray out.bmp       # 플래시 -> MCU 흑백 변환 -> UART -> PC
  python3 bmp_link.py test                                    # 보드 없이 자체 점검

Windows 는 PORT 자리에 COM5 처럼 (장치 관리자 → 포트 → STLink Virtual COM Port).
pip3 install pyserial 필요 (test 는 불필요).
"""
import argparse
import io
import sys
import time

STX, ETX, ACK, NACK = 0x02, 0x03, 0x79, 0x1F
PAGE = 256
FLASH_BYTES = 4 << 20


def frame(payload):
    return bytes([STX]) + payload + bytes([ETX, sum(payload) & 0xFF])


def read_frame(port, timeout):
    """MCU 가 보낸 다음 올바른 프레임의 payload. 시간 초과면 None. 깨진 프레임은 건너뛴다."""
    end = time.monotonic() + timeout

    def get(n):
        buf = b''
        while len(buf) < n:
            if time.monotonic() > end:
                return None
            buf += port.read(n - len(buf))
        return buf

    while True:
        b = get(1)
        if b is None:
            return None
        if b[0] != STX:
            continue
        head = get(1)
        if head is None:
            return None
        if head[0] in (ACK, NACK):
            n = 2                                   # code idx
        elif head[0] == ord('0'):
            ch = get(1)
            if ch is None:
                return None
            head += ch
            n = {ord('0'): 5, ord('9'): 4 + PAGE}.get(ch[0])   # '0''0' id[3] / '0''9' idxH idxL data[256]
            if n is None:
                continue
        else:
            continue
        rest = get(n - len(head) + 2)
        if rest is None:
            return None
        payload = head + rest[:-2]
        if rest[-2] == ETX and rest[-1] == sum(payload) & 0xFF:
            return payload


def wait_ack(port, idx, timeout):
    end = time.monotonic() + timeout
    while (left := end - time.monotonic()) > 0:
        p = read_frame(port, left)
        if p is None:
            break
        if p[0] == NACK:
            sys.exit(f'MCU NACK (idx {p[1]:#04x})')
        if p[0] == ACK and p[1] == idx:
            return True
        # 다른 번호 ACK = 재전송 때문에 늦게 온 중복 ACK → 무시
    return False


def send_until_ack(port, f, idx, tries=5, timeout=2.0):
    # timeout 2 s > 섹터 지우기 최대 400 ms. 책 방식 stop-and-wait 가 ST-LINK VCP(RTS/CTS 없음)의 흐름 제어
    for _ in range(tries):
        port.write(f)
        if wait_ack(port, idx, timeout):
            return
    sys.exit(f'frame {idx}: ACK 없음')


def ident(port):
    port.reset_input_buffer()
    port.write(frame(b'00'))
    p = read_frame(port, 1.0)
    if p is None or p[:2] != b'00':
        sys.exit(f'응답 이상: {p}')
    ok = p[2:] == b'\xef\x40\x16'
    print('JEDEC ID', p[2:].hex(' '), '(W25Q32 OK)' if ok else '(ef 40 16 이어야 함: 배선/전원 확인)')


def upload(port, path, addr):
    data = open(path, 'rb').read()
    if addr % 4096 or addr + len(data) > FLASH_BYTES:
        sys.exit('addr 는 4 KB 정렬, addr+파일크기 <= 4 MiB')
    port.reset_input_buffer()
    # 책 Ch8 시작 프레임: '0''8' 0x20(SPI flash) 0x31(write) idx=0 Addr[4] Size[4]
    send_until_ack(port, frame(b'08' + bytes([0x20, 0x31, 0x00]) + addr.to_bytes(4, 'big') + len(data).to_bytes(4, 'big')), 0, tries=3)
    n = (len(data) + PAGE - 1) // PAGE
    t = time.monotonic()
    for k in range(n):
        idx = (k + 1) & 0xFF                        # 데이터 프레임 번호는 1 부터, 255 다음 0
        chunk = data[k * PAGE:(k + 1) * PAGE].ljust(PAGE, b'\xff')
        send_until_ack(port, frame(b'08' + bytes([idx]) + chunk), idx)
        if k % 256 == 255 or k == n - 1:
            dt = time.monotonic() - t
            print(f'\r{(k + 1) * PAGE >> 10} / {n * PAGE >> 10} KiB  {dt:.0f} s', end='', flush=True)
    print('\n업로드 완료 (마지막 ACK = 플래시 쓰기 끝)')


def gray(port, out, addr):
    port.reset_input_buffer()
    port.write(frame(b'09' + addr.to_bytes(4, 'big')))
    if not wait_ack(port, ord('9'), 2.0):
        sys.exit('gray 요청 ACK 없음')
    buf, total, idx, t = bytearray(), None, 0, time.monotonic()
    while total is None or len(buf) < total:
        p = read_frame(port, 2.0)
        if p is None:
            sys.exit(f'frame {idx}: 시간 초과')
        if p[0] == NACK:
            sys.exit('MCU NACK (플래시 읽기 오류)')
        if p[:2] != b'09':
            continue
        got = p[2] << 8 | p[3]
        if got != idx & 0xFFFF:
            # shortcut: MCU->PC 는 재전송 없음. 빠진 프레임이 실제로 생기면 PC 가 번호로 재요청하는 Ch 를 추가할 것
            sys.exit(f'frame {got} != {idx} (프레임 유실)')
        buf += p[4:]
        idx += 1
        if total is None:
            total = int.from_bytes(buf[2:6], 'little')   # 첫 프레임 = 흑백 BMP 헤더의 bfSize
        if idx % 256 == 0:
            print(f'\r{len(buf) >> 10} / {total >> 10} KiB  {time.monotonic() - t:.0f} s', end='', flush=True)
    open(out, 'wb').write(buf[:total])
    print(f'\n{out} 저장 ({total} B)')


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
    except SystemExit:
        pass
    print('self-test OK')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('port', help='예: /dev/cu.usbmodem1103, COM5, 또는 test')
    ap.add_argument('cmd', nargs='?', choices=['id', 'upload', 'gray'])
    ap.add_argument('file', nargs='?')
    ap.add_argument('--addr', type=lambda s: int(s, 0), default=0)
    ap.add_argument('--baud', type=int, default=115200)
    a = ap.parse_args()
    if a.port == 'test':
        return selftest()
    if not a.cmd or (a.cmd != 'id' and not a.file):
        ap.error('cmd 와 file 이 필요')
    import serial                                    # test 는 pyserial 없이 돌도록 여기서 import
    with serial.Serial(a.port, a.baud, timeout=0.05) as port:
        if a.cmd == 'id':
            ident(port)
        elif a.cmd == 'upload':
            upload(port, a.file, a.addr)
        else:
            gray(port, a.file, a.addr)


if __name__ == '__main__':
    main()
