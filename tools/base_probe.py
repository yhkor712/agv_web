#!/usr/bin/env python3
"""Base-board probe: find out what the board does with the 2nd command float, and whether it
stops by itself when commands stop. Talks to the board directly over serial (no ROS needed).

Protocol (from ~/SLAM/serial_ws serial_port.py):
  TX 10 B : 0xA0 | float32 v | float32 x2 | 0x0A                         (little endian)
  RX 34 B : 0x0A | 8 x float32 (v, x2, gyro x/y/z, acc x/y/z) | 1 byte

SAFETY: the car moves (max 0.05 m/s, ~30 cm in total). Keep 1 m free around it, stay next to it,
Ctrl+C sends zero. Stop all web-panel modes first (the port must be free).

Usage: python3 tools/base_probe.py /dev/ttyUSB0 [--listen]
  --listen : only read and print frames for 5 s (car does not move)
"""
import math
import struct
import sys
import time

import serial

V_TEST = 0.05          # m/s
X2_TEST = 0.3          # value sent as the 2nd float
WHEELBASE = 0.15       # m (from the old TEB params)
FRAME_LEN = 34


def cmd(ser, v, x2):
    ser.write(b'\xa0' + struct.pack('<ff', v, x2) + b'\x0a')


class Reader(object):
    """Re-synchronising frame reader: a frame is accepted only if it starts with 0x0A and all 8
    floats are finite and plausible; otherwise slide by one byte."""

    def __init__(self, ser):
        self.ser = ser
        self.buf = bytearray()
        self.tails = {}
        self.bad = 0

    def frames(self):
        self.buf += self.ser.read(self.ser.in_waiting or 1)
        out = []
        while len(self.buf) >= FRAME_LEN:
            if self.buf[0] != 0x0A:
                del self.buf[0]
                self.bad += 1
                continue
            vals = struct.unpack('<8f', bytes(self.buf[1:33]))
            if not all(math.isfinite(x) and abs(x) < 1000 for x in vals):
                del self.buf[0]
                self.bad += 1
                continue
            tail = self.buf[33]
            self.tails[tail] = self.tails.get(tail, 0) + 1
            del self.buf[:FRAME_LEN]
            out.append((time.time(), vals))
        return out


def collect(rd, seconds, send=None):
    t_end = time.time() + seconds
    got = []
    next_tx = 0.0
    while time.time() < t_end:
        if send and time.time() >= next_tx:
            send()
            next_tx = time.time() + 0.1
        got += rd.frames()
        time.sleep(0.005)
    return got


def mean(xs):
    return sum(xs) / len(xs) if xs else float('nan')


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        return 2
    port = sys.argv[1]
    listen = '--listen' in sys.argv
    ser = serial.Serial(port, 115200, timeout=0.02)
    rd = Reader(ser)
    try:
        print('== 0. 静止读取 3 s')
        cmd(ser, 0.0, 0.0)
        rest = collect(rd, 5.0 if listen else 3.0)
        if not rest:
            print('收不到任何帧：端口不对，或下控板没上电。')
            return 1
        print('  帧数 %d (%.1f Hz)，丢弃字节 %d，帧尾字节统计 %s'
              % (len(rest), len(rest) / (rest[-1][0] - rest[0][0] + 1e-9), rd.bad,
                 {hex(k): v for k, v in rd.tails.items()}))
        for _, v in rest[:3] + rest[-2:]:
            print('  v=%7.3f x2=%7.3f g=(%7.3f %7.3f %7.3f) a=(%6.2f %6.2f %6.2f)' % v)
        gz0 = mean([f[1][4] for f in rest])
        print('  静止时 gyro z 平均 = %.4f（零偏）' % gz0)
        if listen:
            return 0

        input('\n车子会以 %.2f m/s 前进约 30 cm。确认周围 1 m 无障碍后按 Enter（Ctrl+C 取消）...' % V_TEST)

        print('== 1. 超时测试：只送一次前进指令，然后 2 s 不再送')
        cmd(ser, V_TEST, 0.0)
        t0 = time.time()
        fr = collect(rd, 2.0)
        cmd(ser, 0.0, 0.0)
        for t, v in fr[::max(1, len(fr) // 10)]:
            print('  t=%.2fs  回报 v=%.3f' % (t - t0, v[0]))
        late = [v[0] for t, v in fr if t - t0 > 1.5]
        if late and abs(mean(late)) < 0.01:
            print('  => 下控板会自己停（有超时）')
        else:
            print('  => 1.5 s 后仍在走：下控板【没有】超时停车，派这边必须加 watchdog')
        collect(rd, 1.5, send=lambda: cmd(ser, 0.0, 0.0))

        print('== 2. 第二个 float 的意义：v=%.2f，x2=%.2f，持续 3 s' % (V_TEST, X2_TEST))
        fr = collect(rd, 3.0, send=lambda: cmd(ser, V_TEST, X2_TEST))
        collect(rd, 1.5, send=lambda: cmd(ser, 0.0, 0.0))
        steady = fr[len(fr) // 3:]
        v_rep = mean([f[1][0] for f in steady])
        x2_rep = mean([f[1][1] for f in steady])
        gz = mean([f[1][4] for f in steady]) - gz0
        exp_angle = v_rep * math.tan(X2_TEST) / WHEELBASE
        print('  回报 v=%.3f  回报 x2=%.3f  gyro z(去零偏)=%.3f rad/s' % (v_rep, x2_rep, gz))
        print('  若 x2 是【转向角】预期 |gz|≈%.3f；若是【角速度】预期 |gz|≈%.3f'
              % (abs(exp_angle), X2_TEST))
        if abs(abs(gz) - abs(exp_angle)) < abs(abs(gz) - X2_TEST):
            print('  => 比较像【转向角 (rad)】')
        else:
            print('  => 比较像【角速度 (rad/s)】')
        print('  （另外请目视：送 x2>0 时车往左转还是右转？）')
        return 0
    except KeyboardInterrupt:
        print('\n中断')
        return 130
    finally:
        for _ in range(3):
            cmd(ser, 0.0, 0.0)
            time.sleep(0.05)
        ser.close()


if __name__ == '__main__':
    sys.exit(main())
