#!/usr/bin/env python3
"""펌웨어 bmp_gray.c 와 bmp_link.py gray_reference(run 의 PASS/FAIL 기준값)가 같은 바이트를 내는지 확인.

  python3 pc/test_gray_match.py          # cc(clang/gcc) 필요
"""
import os
import random
import subprocess
import sys
import tempfile

import bmp_link as L

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)


def main():
    rng = random.Random(1)
    cases = [(1, 1), (2, 3), (3, -2), (4, 1), (5, 7), (41, -7), (640, 480), (2048, 4), (2048, -3)]
    cases += [(rng.randint(1, 300), rng.choice([-1, 1]) * rng.randint(1, 60)) for _ in range(40)]
    with tempfile.TemporaryDirectory() as d:
        exe = os.path.join(d, 'gray_file')
        subprocess.run([os.environ.get('CC', 'cc'), '-O1', '-Wall', '-Wextra', '-Werror', '-I' + os.path.join(ROOT, 'Core/Inc'),
                        os.path.join(HERE, 'gray_file.c'), os.path.join(ROOT, 'Core/Src/bmp_gray.c'), '-o', exe], check=True)
        src, out = os.path.join(d, 'in.bmp'), os.path.join(d, 'out.bmp')
        for w, h in cases:
            b = L.make_bmp(w, h, bytes(rng.getrandbits(8) for _ in range(w * abs(h) * 3)))
            open(src, 'wb').write(b)
            subprocess.run([exe, src, out], check=True)
            got, ref = open(out, 'rb').read(), L.gray_reference(b)
            if got != ref:
                sys.exit(f'FAIL {w}x{h}: {L.compare(got, ref)[1]}')
        # 둘 다 거부해야 하는 입력 (32-bit)
        bad = L.make_bmp(3, 2, bytes(18))
        bad = bad[:28] + b'\x20' + bad[29:]
        open(src, 'wb').write(bad)
        assert subprocess.run([exe, src, out]).returncode == 2
        try:
            L.gray_reference(bad)
            sys.exit('FAIL: gray_reference 가 32-bit 를 받아들임')
        except ValueError:
            pass
    print(f'bmp_gray.c == gray_reference: {len(cases)} cases OK')


if __name__ == '__main__':
    main()
