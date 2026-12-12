#!/usr/bin/env python3
"""PC(bmp_link.py) ↔ MCU(실제 Core/Src/uart_link.c + app.c + bmp_gray.c) 프로토콜 호스트 테스트.

펌웨어 C 코드를 HAL/플래시 대역(pc/sim)과 함께 공유 라이브러리로 빌드하고, 가짜 시리얼로 이어서
프레임 손실, 깨진 바이트, 일부 바이트 손실(프레임이 짧아짐), 지연(PC 시간 초과보다 긴 것 포함)을 넣은 채
upload → gray 를 돌린다. baud 전환('0''7')도: PC 와 MCU 의 baud 가 다르면 바이트가 깨진다.
64 KB 블록 지우기 경계, 지우는 동안 프레임 대기, SPI 클럭 변경('0''6')과 배선 한계(빠른 클럭에서 읽기 깨짐),
흑백 읽기 중 누적하는 Flash CRC(일치 / 플래시 1 B 변조 → 불일치), 칩 표에 없는 JEDEC ID(NACK)도 본다.
회귀(12): 취소된 쓰기가 막 끝날 때 온 새 명령, 잡음 STX 뒤 프레임 대기 타이머, TX 버퍼가 다 찼을 때의 오류 NACK,
RX DMA 재시작 실패 복구, 4 MiB 전체 흑백/CRC, 시작 프레임 f[3], over8 baud 하한.
확인: 업로드가 끝나면 플래시 내용 == 파일, 흑백 결과 == gray_reference.

  python3 pc/test_link_sim.py            # cc(clang/gcc) 필요, 약 2분
"""
import collections
import contextlib
import ctypes
import io
import os
import random
import shutil
import subprocess
import sys
import tempfile
import time

import bmp_link as L

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
TIMEOUT = 0.25          # 테스트용 PC 시간 초과 (보드는 2 s). MCU 의 200 ms 끊긴 프레임 처리보다 길게
REVERT_MS = 700         # 테스트용 LINK_REVERT_MS (보드는 5000)


def build(d):
    lib = os.path.join(d, 'libsim.so')
    src = [os.path.join(HERE, 'sim/sim.c')] + [os.path.join(ROOT, 'Core/Src', f) for f in ('uart_link.c', 'app.c', 'bmp_gray.c')]
    # pc/sim 을 먼저: stm32f4xx_hal.h 대역이 먼저 잡힌다. spi_flash.c 대신 sim.c 의 Flash_* 대역
    subprocess.run([os.environ.get('CC', 'cc'), '-shared', '-fPIC', '-O1', '-Wall', '-Wextra', '-Werror', f'-DLINK_REVERT_MS={REVERT_MS}u',
                    '-I' + os.path.join(HERE, 'sim'), '-I' + os.path.join(ROOT, 'Core/Inc')] + src + ['-o', lib], check=True)
    return lib


class Mcu:
    """시뮬레이션 MCU 하나. 펌웨어 상태가 전역 static 이라 인스턴스마다 라이브러리 사본을 따로 연다."""
    count = 0

    def __init__(self, lib, d, page_us=400, erase_us=150000, min_div=2):
        Mcu.count += 1
        path = os.path.join(d, f'libsim{Mcu.count}.so')
        shutil.copy(lib, path)
        self.c = ctypes.CDLL(path)
        self.c.sim_mem.restype = ctypes.c_void_p
        self.c.sim_stat.restype = ctypes.c_uint32
        self.c.sim_baud.restype = ctypes.c_uint32
        self.c.sim_spi_div.restype = ctypes.c_uint32
        self.c.sim_crc_word.restype = ctypes.c_uint32
        self.c.sim_load.argtypes = [ctypes.c_uint32, ctypes.c_char_p, ctypes.c_uint32]
        self.c.sim_read_err_at.argtypes = [ctypes.c_uint32]
        self.c.sim_rx_fail.argtypes = [ctypes.c_uint32]
        self.c.Link_BaudOk.argtypes = [ctypes.c_uint32, ctypes.c_uint8]
        self.c.Link_BaudOk.restype = ctypes.c_uint8
        assert self.c.sim_init(page_us, erase_us, min_div) == 0
        self.out = ctypes.create_string_buffer(512)
        self.did = ctypes.c_int()

    def rx(self, b):
        self.c.sim_rx(b, len(b))

    def baud(self):
        return self.c.sim_baud()

    def run(self):
        """잠들 때까지(할 일 없음) main 루프를 돌리고, 그동안 보낸 (프레임, 보낼 때 baud) 목록 반환."""
        frames = []
        for _ in range(100000):
            n = self.c.sim_step(self.out, ctypes.byref(self.did))
            if n:
                frames.append((self.out.raw[:n], self.baud()))
            if not self.did.value:
                break
        return frames

    def spin(self, s):
        """s 초 동안 main 루프를 계속 돌림 (실제 보드처럼 1 ms 마다 깸). 보낸 프레임 목록 반환"""
        frames, end = [], time.monotonic() + s
        while time.monotonic() < end:
            frames += self.run()
            time.sleep(0.001)
        return frames

    def spi_div(self):
        return self.c.sim_spi_div()

    def poke(self, addr, v):
        self.c.sim_poke(addr, v)

    def busy(self):
        return bool(self.c.sim_flash_busy())

    def flash(self, addr, n):
        return ctypes.string_at(self.c.sim_mem() + addr, n)

    def stat(self, k):
        return self.c.sim_stat(k)


class LossySerial:
    """pyserial 처럼 쓰는 가짜 포트. 양방향 모두 프레임(= write 한 번 / TX DMA 한 번) 단위로
    drop: 통째로 사라짐, corrupt: 길이는 그대로 바이트 하나 뒤집힘, trunc: 중간이나 끝의 바이트 1~20 개가 사라짐
    (UART overrun 처럼 프레임이 짧아짐), delay: 늦게 도착(뒤 프레임도 순서대로 밀림), burst: 한 번 손실이 나면 이어서 몇 개 더 잃음.
    baudrate: PC 쪽 baud. 보낸 쪽과 받는 쪽 baud 가 다르면 그 프레임은 같은 길이의 쓰레기 바이트가 된다."""

    def __init__(self, mcu, rng, drop=0.0, corrupt=0.0, trunc=0.0, delay=0.0, delay_s=0.0, burst=0):
        self.mcu, self.rng = mcu, rng
        self.drop, self.corrupt, self.trunc, self.delay, self.delay_s, self.burst = drop, corrupt, trunc, delay, delay_s, burst
        self.baudrate = 115200
        self.to_mcu, self.to_pc = collections.deque(), collections.deque()
        self.rxbuf = bytearray()
        self.burst_left = {'tx': 0, 'rx': 0}
        self.stats = collections.Counter()

    def _garble(self, f):
        self.stats['baud_garbled'] += 1
        return bytes(self.rng.getrandbits(8) for _ in f)

    def _channel(self, q, f, way, baud):
        if self.burst_left[way] > 0 or self.rng.random() < self.drop:
            if self.burst_left[way] > 0:
                self.burst_left[way] -= 1
            else:
                self.burst_left[way] = self.burst
            self.stats[way + '_drop'] += 1
            return
        if self.rng.random() < self.corrupt:
            f = bytearray(f)
            f[self.rng.randrange(len(f))] ^= 1 << self.rng.randrange(8)
            f = bytes(f)
            self.stats[way + '_corrupt'] += 1
        if len(f) > 2 and self.rng.random() < self.trunc:
            k = self.rng.randint(1, min(20, len(f) - 1))
            pos = len(f) - k if self.rng.random() < 0.3 else self.rng.randrange(1, len(f) - k + 1)
            f = f[:pos] + f[pos + k:]
            self.stats[way + '_trunc'] += 1
        due = time.monotonic()
        if self.rng.random() < self.delay:
            due += self.delay_s
            self.stats[way + '_delay'] += 1
        if q and q[-1][0] > due:                      # 직렬 회선: 앞 프레임보다 먼저 도착할 수 없음
            due = q[-1][0]
        q.append((due, f, baud))

    def _pump(self):
        now = time.monotonic()
        got = False
        while self.to_mcu and self.to_mcu[0][0] <= now:
            _, f, baud = self.to_mcu.popleft()
            self.mcu.rx(f if baud == self.mcu.baud() else self._garble(f))
            got = True
        for f, baud in self.mcu.run():
            self._channel(self.to_pc, f, 'rx', baud)
        while self.to_pc and self.to_pc[0][0] <= now:
            _, f, baud = self.to_pc.popleft()
            self.rxbuf += f if baud == self.baudrate else self._garble(f)
        return got

    def write(self, f):
        self._channel(self.to_mcu, bytes(f), 'tx', self.baudrate)
        self._pump()

    def flush(self):
        pass

    def idle(self, s):
        """PC 가 아무것도 안 보내고 s 초 지남 (MCU 는 계속 돈다)"""
        end = time.monotonic() + s
        while time.monotonic() < end:
            self._pump()
            time.sleep(0.001)

    def read(self, n):
        end = time.monotonic() + 0.005               # 실제 포트의 짧은 읽기 timeout 자리
        while True:
            self._pump()
            if self.rxbuf:
                b = bytes(self.rxbuf[:n])
                del self.rxbuf[:n]
                return b
            if time.monotonic() > end:
                return b''
            time.sleep(0.0002)

    def reset_input_buffer(self):
        self._pump()
        self.rxbuf.clear()

    def clean(self):
        self.drop = self.corrupt = self.trunc = self.delay = 0.0
        self.burst_left = {'tx': 0, 'rx': 0}


def payloads(frames):
    """Mcu.run() 의 (프레임, baud) 목록 → payload 목록 (STX/ETX/CHK 확인)"""
    out = []
    for f, _ in frames:
        assert f[0] == L.STX and f[-2] == L.ETX and f[-1] == sum(f[1:-2]) & 0xFF, f
        out.append(f[1:-2])
    return out


def start_frame(addr, size, kind=0x20):
    return L.frame(b'08' + bytes([kind, 0x31, 0x00]) + addr.to_bytes(4, 'big') + size.to_bytes(4, 'big'))


def check_upload(lib, d, name, data, addr, window, **faults):
    """손실을 넣은 채 업로드 → 플래시 확인. 반환: (재전송 수, 채널 통계)"""
    mcu = Mcu(lib, d)
    port = LossySerial(mcu, random.Random(name), **faults)
    with contextlib.redirect_stdout(io.StringIO()):
        dt, retx = L.upload(port, data, addr, window, timeout=TIMEOUT, tries=8)
    port.clean()
    t = time.monotonic() + 0.5                       # 마지막 ACK 뒤엔 남은 쓰기가 없어야 하지만, 혹시 몰라 조금 기다려 봄
    while time.monotonic() < t and mcu.flash(addr, len(data)) != data:
        port._pump()
        time.sleep(0.001)
    got = mcu.flash(addr, len(data))
    assert got == data, f'{name}: 플래시 내용 다름 (첫 차이 {next(i for i in range(len(data)) if got[i] != data[i])})'
    assert mcu.stat(2) == 0, f'{name}: 잘못된 주소로 쓰기'
    assert mcu.stat(5) == 0, f'{name}: 페이지 쓰기 결과를 보기 전에 다른 플래시 작업 시작'
    pages = (len(data) + 255) // 256
    assert mcu.stat(0) == pages, f'{name}: 페이지 쓰기 {mcu.stat(0)} 번 != {pages} (중복 쓰기?)'
    return mcu, port, dt, retx


def main():
    rng = random.Random(7)
    w, h = 97, -61                                   # 패딩 있는 폭, top-down. 약 18 KB = 70 프레임 (번호 255 → 0 넘김은 아래 큰 파일로)
    bmp = L.make_bmp(w, h, bytes(rng.getrandbits(8) for _ in range(w * abs(h) * 3)))
    big = bytes(rng.getrandbits(8) for _ in range(300 * 256 + 77))   # 301 프레임: idx 가 255 → 0 으로 넘어감, 마지막은 짧음
    with tempfile.TemporaryDirectory() as d:
        lib = build(d)
        results = []

        def case(name, data, addr, window, **faults):
            t = time.monotonic()
            mcu, port, dt, retx = check_upload(lib, d, name, data, addr, window, **faults)
            s = dict(port.stats)
            results.append((name, window, retx, s, time.monotonic() - t))
            return mcu, port, retx, s

        # 1) 손실 없음: window 1/4/8/16/32 모두 재전송 0
        for win in (1, 4, 8, 16, 32, 64):
            _, _, retx, _ = case(f'clean w{win}', big, 0x20000, win)
            assert retx == 0, f'손실 없는데 재전송 {retx}'

        # 2) 프레임 손실 (PC→MCU 데이터, MCU→PC ACK 모두), 깨진 바이트, 연속 손실
        for win in (1, 4, 8, 16):
            _, _, retx, s = case(f'drop10% w{win}', big, 0x20000, win, drop=0.10)
            assert retx > 0 and s.get('tx_drop') and s.get('rx_drop')
        _, _, retx, s = case('drop5% w64', big, 0x20000, 64, drop=0.05)
        assert retx > 0
        case('corrupt8% w8', big, 0x20000, 8, corrupt=0.08)
        case('burst w8', big, 0x20000, 8, drop=0.03, burst=4)

        # 2b) 일부 바이트만 사라짐: 뒤에 아무것도 안 오면 MCU 는 200 ms 뒤 RX 큐만 비우고 업로드는 계속.
        #     w1 은 모든 프레임이 윈도우의 마지막이라 이 경로를 매번 탄다
        for win in (1, 8):
            _, _, retx, s = case(f'trunc5% w{win}', big, 0x20000, win, trunc=0.05)
            assert s.get('tx_trunc') and retx > 0
        case('trunc+drop w16', big, 0x20000, 16, trunc=0.04, drop=0.04)

        # 2c) PC 가 업로드 중간에 멈췄다가(프로그램 재시작) 처음부터 다시: MCU 는 업로드 중에 온 시작 프레임을 알아보고 새로 시작
        mcu = Mcu(lib, d)
        port = LossySerial(mcu, random.Random(3))
        real_write, n_w = port.write, [0]

        def write_then_die(f):
            n_w[0] += 1
            if n_w[0] > 120:
                raise KeyboardInterrupt
            real_write(f)
        port.write = write_then_die
        with contextlib.redirect_stdout(io.StringIO()):
            try:
                L.upload(port, big, 0x20000, 8, timeout=TIMEOUT)
                assert False
            except KeyboardInterrupt:
                pass
            port.write = real_write
            t = time.monotonic()
            _, retx = L.upload(port, big[:5000], 0x30000, 8, timeout=TIMEOUT)
        assert retx == 0 and time.monotonic() - t < 1.0 and mcu.flash(0x30000, 5000) == big[:5000]
        results.append(('PC restart mid-upload', 8, retx, {}, time.monotonic() - t))

        # 3) 지연: 일부 프레임이 PC 시간 초과보다 늦게 도착 → 불필요한 재전송, 늦은 중복 ACK, 옛 프레임 재도착
        case('delay w8', big, 0x20000, 8, delay=0.05, delay_s=TIMEOUT * 1.4)
        case('delay+drop w16', big, 0x20000, 16, drop=0.05, delay=0.05, delay_s=TIMEOUT * 1.4)

        # 4) 마지막 ACK 만 잃기: 업로드가 끝난 MCU 가 마지막 프레임 재전송에 ACK 만 다시 보내야 함 (linger)
        mcu = Mcu(lib, d)
        port = LossySerial(mcu, random.Random(1))
        orig = port._channel
        last = (len(big) + 255) // 256 & 0xFF          # 301 & 0xFF = 45: 45 번째 프레임 ACK 다음, 두 번째로 오는 ACK 45 가 마지막
        seen, lost = [], []

        def lose_last_ack(q, f, way, baud):
            if way == 'rx' and f[1:3] == bytes([L.ACK, last]):
                seen.append(f)
                if len(seen) == 2:
                    lost.append(f)
                    return
            orig(q, f, way, baud)
        port._channel = lose_last_ack
        with contextlib.redirect_stdout(io.StringIO()):
            _, retx = L.upload(port, big, 0x20000, 8, timeout=TIMEOUT)
        assert lost and retx == 1 and len(seen) == 3 and mcu.flash(0x20000, len(big)) == big and mcu.stat(0) == 301
        results.append(('lose last ACK w8', 8, retx, {'rx_drop': 1}, 0))
        # 그 뒤 새 업로드(시작 프레임)도 바로 받아야 함
        with contextlib.redirect_stdout(io.StringIO()):
            _, retx = L.upload(port, big[:1000], 0x10000, 8, timeout=TIMEOUT)
        assert retx == 0 and mcu.flash(0x10000, 1000) == big[:1000]

        # 6) baud 전환: 115200 부팅 → '0''7' → 새 baud. 전환 뒤 PC 가 조용하면 MCU 는 부팅 baud 로 복귀
        mcu = Mcu(lib, d)
        port = LossySerial(mcu, random.Random(6))
        with contextlib.redirect_stdout(io.StringIO()):
            assert mcu.baud() == 115200 and L.ping(port)
            L.connect(port, 921600, revert_s=REVERT_MS / 1000)
            assert mcu.baud() == 921600 and port.baudrate == 921600
            _, retx = L.upload(port, big, 0x20000, 8, timeout=TIMEOUT)
            assert retx == 0 and mcu.flash(0x20000, len(big)) == big
            L.set_baud(port, 2000000, over8=True)    # 전환 상태에서 다시 전환
            assert mcu.baud() == 2000000
            # PCLK1 50 MHz 로 못 만드는 baud → NACK, baud 그대로: over8 한계(6.25 M) 초과, over16 한계(3.125 M) 초과,
            # 오차 2.5 % (2.7 M over16: BRR 18 또는 19), 범위 밖
            for bad, o8 in ((7000000, True), (4000000, False), (2700000, False), (100, False)):
                try:
                    L.set_baud(port, bad, o8)
                    assert False, bad
                except L.LinkError:
                    pass
                assert mcu.baud() == 2000000 and L.ping(port)
            # PC 가 업로드 도중 사라짐 (시작 프레임만 보내고 끝)
            port.write(L.frame(b'08' + bytes([0x20, 0x31, 0x00]) + (0x40000).to_bytes(4, 'big') + (600).to_bytes(4, 'big')))
            assert L.wait_ack(port, 0, 1.0)
            port.idle(REVERT_MS / 1000 + 0.3)        # 조용함 → 부팅 baud 로 복귀
            assert mcu.baud() == 115200
            port.baudrate = 921600
            assert not L.ping(port)                  # baud 가 다르면 응답 없음
            # 새 실행: 남은 업로드가 있어도 ping/baud 전환을 받아야 함 (다른 명령 = 새 세션)
            L.connect(port, 921600, revert_s=REVERT_MS / 1000)
            assert mcu.baud() == 921600
            _, retx = L.upload(port, big[:3000], 0x40000, 8, timeout=TIMEOUT)
            assert retx == 0 and mcu.flash(0x40000, 3000) == big[:3000]
            L.disconnect(port)                       # 정상 disconnect → 바로 115200
            assert mcu.baud() == 115200 and port.baudrate == 115200
            L.set_baud(port, 921600)                 # 다음 실행이 115200 으로 열면: 보드는 921600 에 남아 있음
            port.baudrate = 115200
            t = time.monotonic()
            L.connect(port, 921600, revert_s=REVERT_MS / 1000)   # 기다렸다가 다시 연결
            assert mcu.baud() == 921600 and time.monotonic() - t < 3
        results.append(('baud switch/revert', 8, 0, {k: v for k, v in port.stats.items()}, 0))

        # 5) run 전체 (upload → 실제 app.c/bmp_gray.c 흑백 → 비교 → CSV): 손실 넣고 PASS
        mcu = Mcu(lib, d)
        port = LossySerial(mcu, random.Random(5))
        with contextlib.redirect_stdout(io.StringIO()):
            L.connect(port, 921600)
        port.drop, port.trunc, port.delay, port.delay_s = 0.05, 0.03, 0.03, TIMEOUT * 1.4
        src, out, log = os.path.join(d, 'in.bmp'), os.path.join(d, 'out.bmp'), os.path.join(d, 't.csv')
        open(src, 'wb').write(bmp)
        real_recv = L.gray_recv

        def recv_clean(p, a, length=0):              # MCU→PC 흑백은 재전송이 없으니(README 제한) 이 구간은 손실 없이
            p.clean()
            return real_recv(p, a, length)
        L.gray_recv = recv_clean
        try:
            with contextlib.redirect_stdout(io.StringIO()):
                ok = L.run(port, src, 0x10000, 921600, 'sim', out, log, window=8, timeout=TIMEOUT)
        finally:
            L.gray_recv = real_recv
        assert ok and open(out, 'rb').read() == L.gray_reference(bmp)
        c = {k: i for i, k in enumerate(L.CSV_FIELDS)}
        row = open(log, encoding='utf-8').read().splitlines()[1].split(',')
        assert (row[c['baud']] == row[c['gray_baud']] == '921600' and row[c['spi']] == '6.25' and row[c['window']] == '8'
                and row[c['flash_crc']] == 'PASS' and row[c['result']] == 'PASS' and mcu.baud() == 921600), row
        results.append(('run (gray via app.c)', 8, int(row[c['retx']]), dict(port.stats), 0))

        # 5b) run --gray-baud: 업로드 2 Mbaud → '0''7' → 흑백 1 Mbaud (실제 uart_link.c 전환). baud 가 어긋나면 바이트가 깨져 FAIL
        mcu = Mcu(lib, d)
        port = LossySerial(mcu, random.Random(55))
        with contextlib.redirect_stdout(io.StringIO()):
            L.connect(port, 2000000)
            assert mcu.baud() == 2000000
            ok = L.run(port, src, 0x10000, 2000000, 'split', out, log, window=8, timeout=TIMEOUT, gray_baud=1000000)
        assert ok and open(out, 'rb').read() == L.gray_reference(bmp) and mcu.baud() == 1000000 and port.baudrate == 1000000
        assert port.stats['baud_garbled'] == 0, port.stats
        row = open(log, encoding='utf-8').read().splitlines()[-1].split(',')
        assert row[c['baud']] == '2000000' and row[c['gray_baud']] == '1000000' and row[c['result']] == 'PASS', row
        with contextlib.redirect_stdout(io.StringIO()):
            L.disconnect(port)
        assert mcu.baud() == 115200
        results.append(('run upload 2M / gray 1M', 8, int(row[c['retx']]), dict(port.stats), 0))

        # 7) 64 KB 블록 지우기 경계: 0x50000 부터 2 블록 + 300 B → 블록 3 개를 각 첫 페이지에서 한 번씩 지움
        B = L.FLASH_BLOCK
        blk = bytes(rng.getrandbits(8) for _ in range(2 * B + 300))
        mcu, port, dt, retx = check_upload(lib, d, 'block boundary', blk, 0x50000, 8)
        assert mcu.stat(1) == 3, f'블록 지우기 {mcu.stat(1)} 번 != 3'
        assert mcu.flash(0x50000 + len(blk), B - 300) == b'\xff' * (B - 300)   # 마지막 블록 나머지는 지워짐 (README 제한)
        assert mcu.flash(0x4FF00, 256) == b'\xa5' * 256 and mcu.flash(0x80000, 256) == b'\xa5' * 256   # 앞뒤 블록은 그대로
        results.append(('block boundary 3 blk', 8, retx, {}, dt))
        # 플래시 끝 블록에 딱 맞게는 받고, 1 B 넘으면 / 블록 정렬 아니면 NACK
        with contextlib.redirect_stdout(io.StringIO()):
            _, retx = L.upload(port, blk[:B], L.FLASH_BYTES - B, 8, timeout=TIMEOUT)
        assert mcu.flash(L.FLASH_BYTES - B, B) == blk[:B]
        for addr, size in ((L.FLASH_BYTES - B, B + 1), (0x51000, 100), (0x50100, 100), (L.FLASH_BYTES, 1)):
            port.reset_input_buffer()
            port.write(L.frame(b'08' + bytes([0x20, 0x31, 0x00]) + addr.to_bytes(4, 'big') + size.to_bytes(4, 'big')))
            p = L.read_frame(port, 1.0)
            assert p is not None and p[0] == L.NACK, (hex(addr), size, p)
        try:
            L.upload(port, blk[:100], 0x1000, 8)
            assert False
        except L.LinkError as e:
            assert '64 KB' in str(e)

        # 8) 지우는 동안 프레임 대기: 링(16 페이지)이 차면 프레임은 RX 큐에서 기다리고 ACK 가 늦어진다
        #    PC 시간 초과 > 지우기 시간: 재전송 없이 끝, 블록마다 지우기 시간만큼 걸림
        mcu, port, dt, retx = check_upload(lib, d, 'erase wait', blk, 0x50000, 16)
        assert retx == 0 and dt >= 3 * 0.15, (retx, dt)
        results.append(('erase 150ms, PC 0.25s w16', 16, retx, {}, dt))
        #    지우기가 PC 시간 초과보다 김 (데이터시트 max 쪽): PC 가 재전송해도 중복/옛 프레임은 버려지고 한 번씩만 쓰임
        mcu = Mcu(lib, d, erase_us=400000)
        port = LossySerial(mcu, random.Random(8))
        t = time.monotonic()
        with contextlib.redirect_stdout(io.StringIO()):
            _, retx = L.upload(port, blk, 0x50000, 16, timeout=TIMEOUT, tries=8)
        assert retx > 0 and mcu.flash(0x50000, len(blk)) == blk and mcu.stat(0) == (len(blk) + 255) // 256 and mcu.stat(1) == 3
        results.append(('erase 400ms > PC 0.25s w16', 16, retx, {}, time.monotonic() - t))

        # 9) SPI 클럭 '0''6': 부팅 6.25 MHz(div 8) → 12.5 / 25. 바꾼 뒤 JEDEC ID 확인
        mcu = Mcu(lib, d)
        port = LossySerial(mcu, random.Random(9))
        with contextlib.redirect_stdout(io.StringIO()):
            assert mcu.spi_div() == 8
            L.connect(port, 921600, spi=25.0)
            assert mcu.spi_div() == 2
            open(src, 'wb').write(bmp)
            assert L.run(port, src, 0x60000, 921600, 'spi25', out, log, window=8, timeout=TIMEOUT, spi=25.0)
            L.set_spi(port, 12.5)
            assert mcu.spi_div() == 4
            for bad in (0, 1, 3, 16):                 # 2/4/8 이 아니면 NACK, 클럭 그대로
                port.reset_input_buffer()
                port.write(L.frame(b'06' + bytes([bad])))
                p = L.read_frame(port, 1.0)
                assert p == bytes([L.NACK, ord('6')]) and mcu.spi_div() == 4, (bad, p)
            # 지우는 중에 온 변경은 플래시가 idle 이 될 때까지 기다렸다가 처리 (바쁠 때 SPI 를 건드리지 않음)
            port.write(L.frame(b'08' + bytes([0x20, 0x31, 0x00]) + (0x70000).to_bytes(4, 'big') + (600).to_bytes(4, 'big')))
            assert L.wait_ack(port, 0, 1.0)
            port.write(L.frame(b'08\x01' + bytes(256)))   # 블록 첫 페이지 → 지우기 시작 (150 ms)
            assert L.wait_ack(port, 1, 1.0) and mcu.busy()
            t = time.monotonic()
            port.write(L.frame(b'06\x02'))
            assert L.wait_ack(port, ord('6'), 3.0)
            waited = time.monotonic() - t
            assert waited > 0.08 and mcu.spi_div() == 2 and mcu.stat(3) == 0 and mcu.stat(5) == 0, (waited, mcu.stat(3), mcu.stat(5))
            L.disconnect(port)                        # 부팅 상태로: SPI 6.25, 115200
            assert mcu.spi_div() == 8 and mcu.baud() == 115200
        results.append(('spi 25/12.5, change waits erase', 8, 0, {}, waited))
        # 배선이 12.5 MHz 까지만 견디는 보드 (sim min_div 4): 25 MHz 는 JEDEC ID 가 깨져 set_spi 가 실패, 12.5 는 PASS
        mcu = Mcu(lib, d, min_div=4)
        port = LossySerial(mcu, random.Random(10))
        with contextlib.redirect_stdout(io.StringIO()):
            try:
                L.connect(port, 921600, spi=25.0)
                assert False
            except L.LinkError as e:
                assert 'JEDEC' in str(e), e
            L.set_spi(port, 12.5)
            assert L.run(port, src, 0x60000, 921600, 'spi12', out, log, window=8, timeout=TIMEOUT, spi=12.5)
        results.append(('breadboard limit 12.5 MHz', 8, 0, {}, 0))

        # 10) Flash CRC: 흑백 읽기 중 원본을 STM32 CRC 로 누적 → '0''C'. C 대역(비트 단위)과 PC(zlib 변환)가 같은 값이어야 함
        mcu = Mcu(lib, d)
        assert mcu.c.sim_crc_word(0x12345678) == L.stm32_crc((0x12345678).to_bytes(4, 'little')) == 0xDF8A8A2B
        port = LossySerial(mcu, random.Random(11))
        ncrc = 0
        with contextlib.redirect_stdout(io.StringIO()):
            # gap 0~3 B 로 픽셀 시작 정렬(off & 3)을 다 돌리고, tail 로 파일 길이 % 4 도 다 돌림. gap/tail 600·300 B 는 aux 조각 여러 개
            for gap, tail, w in ((0, 0, 97), (1, 3, 5), (2, 1, 41), (3, 2, 2), (17, 0, 13), (600, 300, 30), (1, 0, 2048)):
                f = L.make_bmp(w, -3 if w == 2048 else 9, bytes(rng.getrandbits(8) for _ in range(w * (3 if w == 2048 else 9) * 3)),
                               gap=bytes(rng.getrandbits(8) for _ in range(gap)), tail=bytes(rng.getrandbits(8) for _ in range(tail)))
                L.upload(port, f, 0x90000, 8, timeout=TIMEOUT)
                g, crc, n = L.gray_recv(port, 0x90000, len(f))
                assert g == L.gray_reference(f) and (crc, n) == L.flash_crc(f), (gap, tail, w, hex(crc), n)
                # Len 0: 픽셀 끝까지(4 의 배수로 올림)
                g, crc0, n0 = L.gray_recv(port, 0x90000)
                end = L.bmp_info(f)[3] + L.bmp_info(f)[4] * L.bmp_info(f)[2]
                assert n0 == (end + 3) & ~3 and crc0 == L.stm32_crc(mcu.flash(0x90000, n0)), (gap, tail, w)
                ncrc += 1
            assert mcu.stat(4) == 0, f'정렬 안 된 버퍼로 HAL_CRC_Accumulate {mcu.stat(4)} 번'
            # 플래시 1 B 변조: 헤더 예약 바이트 / gap / 픽셀 / tail / 0xFF 채움 자리. 흑백은 픽셀 변조 때만 달라지고 CRC 는 모두 잡아야 함
            f = L.make_bmp(30, 9, bytes(rng.getrandbits(8) for _ in range(30 * 9 * 3)), gap=b'G' * 10, tail=b'T' * 5)
            off = L.BMP_HDR + 10
            for where, pos, gray_same in (('header', 6, True), ('gap', L.BMP_HDR + 4, True), ('pixel', off + 100, False),
                                          ('tail', len(f) - 2, True), ('pad', len(f) + 1, True)):
                L.upload(port, f, 0x90000, 8, timeout=TIMEOUT)
                orig = mcu.flash(0x90000 + pos, 1)[0]
                mcu.poke(0x90000 + pos, orig ^ 0x10)
                g, crc, n = L.gray_recv(port, 0x90000, len(f))
                want, wn = L.flash_crc(f)
                assert n == wn and crc != want, where
                assert (g == L.gray_reference(f)) == gray_same, where
                ncrc += 1
        # run 결과: 변조하면 Flash CRC FAIL, result FAIL
        mcu2 = Mcu(lib, d)
        port2 = LossySerial(mcu2, random.Random(12))
        open(src, 'wb').write(f)
        real_recv = L.gray_recv

        def tamper_then_recv(p, a, length=0):
            mcu2.poke(a + L.BMP_HDR + 4, 0x00)        # gap 1 B
            return real_recv(p, a, length)
        L.gray_recv = tamper_then_recv
        try:
            with contextlib.redirect_stdout(io.StringIO()):
                ok = L.run(port2, src, 0xA0000, 115200, 'tamper', out, log, window=8, timeout=TIMEOUT)
        finally:
            L.gray_recv = real_recv
        row = open(log, encoding='utf-8').read().splitlines()[-1].split(',')
        assert (not ok and row[c['flash_crc']] == 'FAIL' and row[c['result']] == 'FAIL'
                and 'Flash CRC' in ','.join(row[c['note']:])), row
        results.append(('flash CRC match/tamper', 8, 0, {'cases': ncrc + 1}, 0))

        # 11) JEDEC ID 가 칩 표에 없음 (Flash_Chip() == NULL): ID 응답은 그대로, 업로드/흑백은 NACK, 플래시는 안 건드림.
        #     칩을 알아보면(spi_flash.c 는 ID 를 읽을 때마다 다시 확인) 바로 정상
        mcu = Mcu(lib, d)
        port = LossySerial(mcu, random.Random(13))
        mcu.c.sim_chip(0)
        with contextlib.redirect_stdout(io.StringIO()):
            assert L.jedec_id(port) == L.JEDEC
            for fn in (lambda: L.upload(port, bmp, 0x10000, 8, timeout=TIMEOUT), lambda: L.gray_recv(port, 0x10000, len(bmp))):
                try:
                    fn()
                    assert False
                except L.LinkError:
                    pass
            assert mcu.stat(0) == 0 and mcu.flash(0x10000, 16) == b'\xa5' * 16
            mcu.c.sim_chip(1)
            _, retx = L.upload(port, bmp, 0x10000, 8, timeout=TIMEOUT)
            g, crc, n = L.gray_recv(port, 0x10000, len(bmp))
        assert retx == 0 and g == L.gray_reference(bmp) and (crc, n) == L.flash_crc(bmp)
        results.append(('unknown chip -> NACK', 8, 0, {}, 0))

        # 12) 회귀
        ID, ACK, NACK = b'00' + L.JEDEC, L.ACK, L.NACK
        # a) 업로드 중 새 명령이 취소된 페이지 쓰기가 막 끝난 순간 도착: main 루프에서 Link_RxParse 가 App_Poll(DlStep) 보다 먼저라
        #    Flash_Busy() == 0 이어도 pageWriting 은 아직 1. 명령은 DlStep 이 쓰기 결과를 본 뒤에 플래시를 써야 함 (sim stat 5 = 그 전에 시작한 작업)
        req9 = b'09' + (0x50000).to_bytes(4, 'big') + bytes(4)
        for cmd, want in ((b'00', ID), (b'06\x08', bytes([ACK, ord('6')])), (req9, bytes([NACK, ord('9')]))):   # 0x50000 은 BMP 가 아님 → NACK
            mcu = Mcu(lib, d, erase_us=10_000_000)   # 지우기가 저절로 끝나지 않게
            mcu.rx(start_frame(0x50000, 600))
            assert payloads(mcu.run()) == [bytes([ACK, 0])]
            mcu.rx(L.frame(b'08\x01' + bytes(256)))  # 블록 첫 페이지 → 지우기 + 쓰기 시작
            assert payloads(mcu.run()) == [bytes([ACK, 1])] and mcu.busy()
            mcu.rx(L.frame(cmd))                     # 새 명령이 RX 큐에 들어오고
            mcu.c.sim_flash_done()                   # 그 사이 쓰기가 끝남 (아직 App_Poll 전)
            got = payloads(mcu.spin(0.02))
            assert got == [want] and mcu.stat(5) == 0, (cmd, got, mcu.stat(5))
        results.append(('cmd as cancelled write ends', 0, 0, {}, 0))

        # b) 잡음 STX 가 프레임 대기 타이머(t0)를 켠 뒤 잡음으로 밝혀져 버려지면 타이머도 초기화해야 함.
        #    잡음 STX(0 ms) → 잡음 바이트 + 올바른 프레임 앞 3 B(120 ms) → 나머지(270 ms): 프레임은 150 ms 에 다 왔으니 (200 ms 이내) 받아야 함
        mcu = Mcu(lib, d)
        f00 = L.frame(b'00')
        mcu.rx(b'\x02')
        assert mcu.spin(0.12) == []
        mcu.rx(b'\x55' + f00[:3])
        assert mcu.spin(0.15) == []
        mcu.rx(f00[3:])
        assert payloads(mcu.spin(0.02)) == [ID]
        results.append(('noise STX resets t0', 0, 0, {}, 0))

        # c) 플래시 오류 NACK 를 낼 때 TX 버퍼 두 개가 다 참 (회선이 느림): 버리지 않고 버퍼가 비면 보낸 뒤 다음 명령을 처리
        #    DlStep: 쓰기가 오류로 끝남(1) / Flash_WritePage 가 바로 HAL_ERROR(2). 시작 ACK 0 (전송 중) + ACK 1 (대기) 로 다 참
        for mode in (1, 2):
            mcu = Mcu(lib, d)
            mcu.c.sim_tx_hold(1)
            mcu.c.sim_write_err(mode)
            mcu.rx(start_frame(0x50000, 600) + L.frame(b'08\x01' + bytes(256)))
            assert mcu.run() == []
            mcu.c.sim_flash_done()
            mcu.rx(L.frame(b'00'))                   # NACK 보다 먼저 처리되면 안 됨
            assert mcu.spin(0.02) == []
            mcu.c.sim_tx_hold(0)
            got = payloads(mcu.spin(0.02))
            assert got == [bytes([ACK, 0]), bytes([ACK, 1]), bytes([NACK, 1]), ID], (mode, got)
        #    RbFail: 흑백 읽기 중 두 번째 읽기(첫 행)가 오류. ACK '9' (전송 중) + 흑백 프레임 0 (대기) 로 다 참
        mcu = Mcu(lib, d)
        f = L.make_bmp(30, 9, bytes(rng.getrandbits(8) for _ in range(30 * 9 * 3)))
        mcu.c.sim_load(0x60000, f, len(f))
        mcu.c.sim_tx_hold(1)
        mcu.c.sim_read_err_at(2)                     # 1 = 헤더(Ch9Func), 2 = 첫 행 → RbFail
        mcu.rx(L.frame(b'09' + (0x60000).to_bytes(4, 'big') + len(f).to_bytes(4, 'big')))
        assert mcu.spin(0.02) == []
        mcu.rx(L.frame(b'00'))
        mcu.c.sim_tx_hold(0)
        got = payloads(mcu.spin(0.02))
        assert len(got) == 4 and got[0] == bytes([ACK, ord('9')]) and got[1][:4] == b'09\x00\x00' and got[2:] == [bytes([NACK, ord('9')]), ID], got
        results.append(('error NACK with TX full', 0, 0, {}, 0))

        # d) RX DMA 재시작 실패: 오류 콜백의 재시작이 실패하면 Link_Poll 이 다시 시도 (여기선 첫 재시도도 실패, 두 번째에 복구).
        #    멈춘 동안 온 프레임은 사라짐 (PC 재전송으로 복구)
        mcu = Mcu(lib, d)
        mcu.c.sim_rx_fail(2)
        mcu.c.sim_uart_error()
        for _ in range(2):
            mcu.rx(L.frame(b'00'))
            assert mcu.run() == []
        mcu.rx(L.frame(b'00'))
        assert payloads(mcu.spin(0.02)) == [ID]
        #    재시작이 실패해 rxStopped 가 선 뒤 다음 오류 콜백(예: TX DMA 오류)이 다시 시작에 성공: Link_Poll 은 돌고 있는 DMA 를
        #    다시 시작하려 들면 안 됨 (rxOld = 0 → 같은 바이트가 큐에 또 들어가 응답이 두 번)
        mcu.c.sim_rx_fail(1)
        mcu.c.sim_uart_error()
        mcu.c.sim_uart_error()
        for _ in range(3):
            mcu.rx(L.frame(b'00'))
            assert payloads(mcu.spin(0.02)) == [ID]
        #    baud 전환 뒤 재시작 실패: Link_Poll 이 다시 시작해 새 baud 로 응답
        port = LossySerial(mcu, random.Random(14))
        mcu.c.sim_rx_fail(1)
        with contextlib.redirect_stdout(io.StringIO()):
            L.set_baud(port, 921600)
            assert mcu.baud() == 921600 and L.ping(port)
        results.append(('RX DMA restart retry', 0, 0, {}, 0))

        # e) '0''9' 칩 전체: Addr 0, Len 4 MiB 를 받아 CRC 가 칩 끝까지. Len 이 1 B 넘거나, Len4 가 칩 끝을 넘으면 NACK
        mcu = Mcu(lib, d)
        mcu.c.sim_fast_read(1)                       # 16384 번 aux 읽기를 빨리
        port = LossySerial(mcu, random.Random(15))
        full = L.make_bmp(4, 2, bytes(range(24)), tail=rng.randbytes(L.FLASH_BYTES - L.BMP_HDR - 24))
        assert len(full) == L.FLASH_BYTES
        mcu.c.sim_load(0, full, len(full))
        with contextlib.redirect_stdout(io.StringIO()):
            g, crc, n = L.gray_recv(port, 0, len(full))
        assert g == L.gray_reference(full) and (crc, n) == L.flash_crc(full) and n == L.FLASH_BYTES
        for addr, n in ((0, L.FLASH_BYTES + 1), (1, L.FLASH_BYTES - 1), (L.FLASH_BYTES - B, B + 1)):
            port.reset_input_buffer()
            port.write(L.frame(b'09' + addr.to_bytes(4, 'big') + n.to_bytes(4, 'big')))
            assert L.read_frame(port, 1.0) == bytes([NACK, ord('9')]), (addr, n)
        #    시작 프레임 f[3] 이 0x20(SPI 플래시)이 아니면 NACK, 업로드 안 함
        mcu = Mcu(lib, d)
        port = LossySerial(mcu, random.Random(16))
        for kind in (0x00, 0x21, 0xFF):
            port.reset_input_buffer()
            port.write(start_frame(0x10000, 600, kind))
            assert L.read_frame(port, 1.0) == bytes([NACK, 0]), kind
        assert mcu.stat(0) == 0
        with contextlib.redirect_stdout(io.StringIO()):
            _, retx = L.upload(port, big[:600], 0x10000, 8, timeout=TIMEOUT)
            try:
                L.upload(port, b'', 0x10000, 8, timeout=TIMEOUT)
                assert False
            except L.LinkError as e:
                assert '빈 파일' in str(e)
        assert retx == 0 and mcu.flash(0x10000, 600) == big[:600] and mcu.stat(0) == 3
        results.append(('Ch9 4 MiB, Ch8 bad f[3]', 0, 0, {}, 0))

        # f) Link_BaudOk: BRR DIV_Mantissa 는 12 비트 → over8 은 PCLK1 / baud <= 32767 (50 MHz 에서 1526 baud 이상). over16 은 1200 도 됨
        ok = mcu.c.Link_BaudOk
        assert [ok(b, o8) for b, o8 in ((1200, 1), (1525, 1), (1526, 1), (1200, 0), (921600, 0), (2000000, 1))] == [0, 0, 1, 1, 1, 1]
        with contextlib.redirect_stdout(io.StringIO()):
            try:
                L.set_baud(port, 1200, over8=True)
                assert False
            except L.LinkError:
                pass
            assert mcu.baud() == 115200 and L.ping(port)
        results.append(('baud over8 1200 -> NACK', 0, 0, {}, 0))

    print(f'{"case":24} {"win":>3} {"retx":>5} {"sec":>5}  faults')
    for name, win, retx, s, dt in results:
        print(f'{name:24} {win:>3} {retx:>5} {dt:5.1f}  ' + ' '.join(f'{k}={v}' for k, v in sorted(s.items())))
    print(f'link sim OK: {len(results)} cases')


if __name__ == '__main__':
    main()
