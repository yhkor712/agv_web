#!/usr/bin/env python3
"""Minimal RPLidar (A1/A2, 115200 baud) driver: legacy SCAN mode -> sensor_msgs/LaserScan on /scan.

Why: on these cars the vendor sllidar driver often fails to start ("Can not start scan",
OPERATION_TIMEOUT, empty scan-mode list) while plain serial SCAN works every time. This driver:
  * STOP + RESET, spins the motor up for 2 s before scanning (first samples take ~1-2 s),
  * re-synchronises on corrupt bytes instead of giving up,
  * restarts the scan by itself if no valid data arrives for 3 s,
  * stops the scan and the motor on exit.

Output matches sllidar_ros2 with angle_compensate:=true, inverted:=false, so the existing
base_link->laser TF and maps stay valid: ROS angle = pi - lidar angle (lidar angles are clockwise
from its 0 mark), 360 bins of 1 deg from -pi, frame 'laser', range 0.15..12 m, inf = no return.

Usage: rplidar_py.py <port> [frame_id]      (needs pyserial + rclpy)
"""
import math
import os
import sys
import time

import serial
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import LaserScan

STOP, RESET, SCAN = b'\xa5\x25', b'\xa5\x40', b'\xa5\x20'
SCAN_DESCRIPTOR = bytes.fromhex('a55a0500004081')
BINS = 360
RANGE_MIN, RANGE_MAX = 0.15, 12.0
NO_DATA_RESTART_S = 3.0


def log(msg):
    sys.stdout.write('[rplidar_py] %s\n' % msg)
    sys.stdout.flush()


class Lidar(object):
    def __init__(self, port):
        self.port = port
        self.s = None

    def open(self):
        self.s = serial.Serial(self.port, 115200, timeout=0.2)

    def start(self):
        """Reset, spin the motor up, start a legacy scan. True if the descriptor came back."""
        s = self.s
        s.write(STOP)
        time.sleep(0.1)
        s.write(RESET)
        time.sleep(2.0)                 # firmware reboots and prints a banner
        s.reset_input_buffer()
        s.dtr = False                   # DTR inactive = motor on (A-series USB adapter)
        time.sleep(2.0)                 # reach speed before asking for samples
        s.reset_input_buffer()
        s.write(SCAN)
        desc = s.read(7)
        if desc != SCAN_DESCRIPTOR:
            log('unexpected scan descriptor %r' % desc.hex())
            return False
        return True

    def stop(self):
        try:
            self.s.write(STOP)
            time.sleep(0.05)
            self.s.dtr = True           # motor off
        except Exception:
            pass

    def close(self):
        try:
            self.stop()
            self.s.close()
        except Exception:
            pass


def valid_node(b):
    """5-byte legacy scan node: S and !S bits complementary, check bit C set."""
    return ((b[0] & 1) ^ ((b[0] >> 1) & 1)) == 1 and (b[1] & 1) == 1


def make_scan(frame_id, stamp, scan_time, ranges):
    m = LaserScan()
    m.header.frame_id = frame_id
    m.header.stamp = stamp
    m.angle_min = -math.pi
    m.angle_increment = 2.0 * math.pi / BINS
    m.angle_max = m.angle_min + m.angle_increment * (BINS - 1)
    m.scan_time = float(scan_time)
    m.time_increment = float(scan_time) / BINS
    m.range_min = RANGE_MIN
    m.range_max = RANGE_MAX
    m.ranges = ranges
    return m


def main():
    port = sys.argv[1] if len(sys.argv) > 1 else '/dev/ttyUSB0'
    frame_id = sys.argv[2] if len(sys.argv) > 2 else 'laser'
    rclpy.init(args=None)
    node = rclpy.create_node('rplidar_node')
    qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST)
    pub = node.create_publisher(LaserScan, 'scan', qos)
    lidar = Lidar(port)
    inf = float('inf')
    try:
        # the port is a link kept by the web server's hw_monitor: wait quietly until it exists
        if not os.path.exists(port):
            log('waiting for %s (lidar not connected)' % port)
            while not os.path.exists(port):
                time.sleep(1.0)
            time.sleep(0.5)
        lidar.open()
        while rclpy.ok():
            if not lidar.start():
                time.sleep(1.0)
                continue
            log('scanning on %s' % port)
            buf = bytearray()
            ranges = [inf] * BINS
            got_any = False
            t_rot = time.monotonic()
            last_valid = time.monotonic()
            published = 0
            while rclpy.ok():
                chunk = lidar.s.read(500)
                if chunk:
                    buf.extend(chunk)
                now = time.monotonic()
                if now - last_valid > NO_DATA_RESTART_S:
                    log('no valid data for %.0f s, restarting scan' % NO_DATA_RESTART_S)
                    break
                i = 0
                n = len(buf)
                while i + 5 <= n:
                    b = buf[i:i + 5]
                    if not valid_node(b):
                        i += 1          # resync byte by byte
                        continue
                    i += 5
                    last_valid = now
                    if b[0] & 1:        # start of a new rotation: publish the previous one
                        if got_any:
                            pub.publish(make_scan(frame_id, node.get_clock().now().to_msg(),
                                                  now - t_rot, ranges))
                            published += 1
                            if published == 1:
                                log('first scan published')
                        ranges = [inf] * BINS
                        got_any = False
                        t_rot = now
                    dist = ((b[3] | (b[4] << 8)) / 4.0) / 1000.0        # m
                    if dist < RANGE_MIN or dist > RANGE_MAX:
                        continue
                    ang = ((b[1] >> 1) | (b[2] << 7)) / 64.0             # deg, clockwise
                    r = math.pi - math.radians(ang)                     # ROS angle (CCW)
                    k = int(math.floor((r + math.pi) / (2.0 * math.pi) * BINS)) % BINS
                    if dist < ranges[k]:
                        ranges[k] = dist
                    got_any = True
                del buf[:i]
                if len(buf) > 4096:     # garbage with no sync: drop it
                    del buf[:-5]
            lidar.stop()
            time.sleep(0.5)
    except KeyboardInterrupt:
        pass
    except Exception as e:  # noqa
        log('error: %s' % e)
    finally:
        lidar.close()
        try:
            node.destroy_node()
            rclpy.shutdown()
        except Exception:
            pass
    sys.exit(0)  # normal exit (not death-by-SIGINT), so the restart loop keeps going


if __name__ == '__main__':
    main()
