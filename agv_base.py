#!/usr/bin/env python3
"""Base-board driver for the AGV (Ackermann car: 2 rear drive motors + steering servo).

Replaces ~/SLAM/serial_ws serial_port_node; the board protocol and firmware are unchanged:
  TX 10 B : 0xA0 | float32 v | float32 x2 | 0x0A                         (little endian)
  RX 34 B : 0x0A | 8 x float32 (v, x2, gyro x/y/z, acc x/y/z) | 1 byte

Subscribes /cmd_vel (geometry_msgs/Twist: linear.x = v [m/s], angular.z = yaw rate [rad/s]).
Publishes /odom (twist only is meaningful; the EKF fuses v + /imu and publishes odom->base_link)
and /imu (frame imu_link).

The 2nd command float is a steering angle (ground test 2026-11-16 with the gyro):
  --mode steer_angle  (default) send delta = atan(L*w/v) / steer_gain, clamped to +-max_steer.
  --mode yaw_rate     send w unchanged (kept for other boards).
steer_gain = actual front-wheel angle / commanded value. Measured ~0.52 on this car (the wheels
turn about half of the commanded angle); with the 0.6 clamp the tightest turn is ~0.47-0.5 m.
The 2nd float the board sends back is NOT the steering angle (it looks like an encoder-based yaw
rate and is noisy with the wheels lifted), so /odom angular.z uses the bias-corrected gyro.

Improvements over the old node: re-synchronising frame parser with plausibility checks,
cmd_vel watchdog (zero after --cmd-timeout s without commands), gyro bias measured at start,
automatic reconnect when the USB serial adapter disappears, no per-command printing.

Usage: agv_base.py <port> [--mode steer_angle|yaw_rate] [--wheelbase 0.15] [--max-steer 0.6]
                          [--steer-gain $AGV_STEER_GAIN or 1.0] [--cmd-timeout 0.5]
"""
import argparse
import math
import os
import signal
import struct
import sys
import threading
import time

import serial
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu

FRAME_LEN = 34
HEADER = 0x0A
V_MIN_FOR_STEER = 0.05      # |v| floor when converting w -> steering angle (keeps it defined at v=0)
BIAS_SAMPLES = 50           # gyro bias = mean of the first N standstill frames
RECONNECT_S = 2.0


def log(msg):
    sys.stdout.write('[agv_base] %s\n' % msg)
    sys.stdout.flush()


def clamp(x, lim):
    return max(-lim, min(lim, x))


class FrameParser(object):
    """Accepts a frame only if it starts with 0x0A and all 8 floats are finite and plausible;
    otherwise drops one byte and tries again (the old node trusted any 0x0A byte)."""

    LIMITS = (5.0, 5.0, 50.0, 50.0, 50.0, 200.0, 200.0, 200.0)

    def __init__(self):
        self.buf = bytearray()
        self.dropped = 0

    def feed(self, data):
        self.buf += data
        out = []
        while len(self.buf) >= FRAME_LEN:
            if self.buf[0] != HEADER:
                del self.buf[0]
                self.dropped += 1
                continue
            vals = struct.unpack('<8f', bytes(self.buf[1:33]))
            if not all(math.isfinite(x) and abs(x) <= lim for x, lim in zip(vals, self.LIMITS)):
                del self.buf[0]
                self.dropped += 1
                continue
            del self.buf[:FRAME_LEN]
            out.append(vals)
        if len(self.buf) > 4096:     # garbage flood: keep the tail only
            self.dropped += len(self.buf) - FRAME_LEN
            del self.buf[:-FRAME_LEN]
        return out


class AgvBase(Node):
    def __init__(self, args):
        super().__init__('agv_base')
        self.port = args.port
        self.mode = args.mode
        self.wheelbase = args.wheelbase
        self.max_steer = args.max_steer
        self.steer_gain = args.steer_gain
        self.cmd_timeout = args.cmd_timeout

        self.odom_pub = self.create_publisher(Odometry, 'odom', 20)
        self.imu_pub = self.create_publisher(Imu, 'imu', 20)
        self.create_subscription(Twist, 'cmd_vel', self.on_cmd, 10)

        self.ser = None
        self.ser_lock = threading.Lock()
        self.parser = FrameParser()
        self.last_cmd_t = None          # monotonic time of the last /cmd_vel
        self.cmd_active = False         # a non-zero command is being applied
        self.bias = None
        self.bias_acc = []
        self.frames = 0
        self.last_rx = time.monotonic()
        self.next_open = 0.0
        self.last_open_error = None
        self.warned_silent = False

        self.create_timer(0.01, self.poll)          # serial RX, 100 Hz
        self.create_timer(0.1, self.watchdog)       # cmd timeout, 10 Hz
        self.create_timer(10.0, self.report)
        log('port %s, mode %s, wheelbase %.3f m, max steer %.2f rad, steer gain %.2f, '
            'cmd timeout %.2f s' % (self.port, self.mode, self.wheelbase, self.max_steer,
                                    self.steer_gain, self.cmd_timeout))

    # ------------------------------------------------------------------ serial
    def open(self):
        now = time.monotonic()
        if self.ser is not None or now < self.next_open:
            return self.ser is not None
        try:
            s = serial.Serial(self.port, 115200, timeout=0)
            s.reset_input_buffer()
            with self.ser_lock:
                self.ser = s
            self.parser = FrameParser()
            self.last_rx = now
            self.warned_silent = False
            self.last_open_error = None
            log('opened %s' % self.port)
            self.send(0.0, 0.0)
            return True
        except Exception as e:  # noqa
            msg = str(e)
            if msg != self.last_open_error:     # log once per distinct error, not every retry
                log('cannot open %s: %s (retrying every %.0f s)' % (self.port, msg, RECONNECT_S))
                self.last_open_error = msg
            self.next_open = now + RECONNECT_S
            return False

    def close(self, why):
        with self.ser_lock:
            s, self.ser = self.ser, None
        if s is not None:
            log('serial closed: %s' % why)
            try:
                s.close()
            except Exception:
                pass
        self.next_open = time.monotonic() + RECONNECT_S

    def send(self, v, x2):
        pkt = b'\xa0' + struct.pack('<ff', float(v), float(x2)) + b'\x0a'
        with self.ser_lock:
            s = self.ser
            if s is None:
                return False
            try:
                s.write(pkt)
                return True
            except Exception as e:  # noqa
                err = e
        self.close('write failed: %s' % err)
        return False

    # ------------------------------------------------------------------ commands
    def to_board(self, v, w):
        if self.mode == 'yaw_rate':
            return v, w
        if abs(w) < 1e-6:
            return v, 0.0
        v_eff = math.copysign(max(abs(v), V_MIN_FOR_STEER), v if v != 0.0 else 1.0)
        delta = math.atan(self.wheelbase * w / v_eff)       # wanted front-wheel angle
        return v, clamp(delta / self.steer_gain, self.max_steer)

    def on_cmd(self, msg):
        v, w = float(msg.linear.x), float(msg.angular.z)
        if not (math.isfinite(v) and math.isfinite(w)):
            return
        self.last_cmd_t = time.monotonic()
        self.cmd_active = abs(v) > 1e-6 or abs(w) > 1e-6
        self.send(*self.to_board(v, w))

    def watchdog(self):
        if self.cmd_active and self.last_cmd_t is not None \
                and time.monotonic() - self.last_cmd_t > self.cmd_timeout:
            log('no /cmd_vel for %.1f s: stopping' % self.cmd_timeout)
            self.cmd_active = False
            self.send(0.0, 0.0)

    # ------------------------------------------------------------------ feedback
    def poll(self):
        if not self.open():
            return
        try:
            with self.ser_lock:
                data = self.ser.read(self.ser.in_waiting or 0) if self.ser else b''
        except Exception as e:  # noqa
            self.close('read failed: %s' % e)
            return
        now = time.monotonic()
        if data:
            for vals in self.parser.feed(data):
                self.publish(vals)
                self.last_rx = now
        if now - self.last_rx > 3.0 and not self.warned_silent:
            log('no data from the base board for 3 s (board off / not booted / wrong port?)')
            self.warned_silent = True
        elif now - self.last_rx <= 3.0:
            self.warned_silent = False

    def publish(self, vals):
        v, x2, gx, gy, gz, ax, ay, az = vals
        self.frames += 1
        if self.bias is None:
            if abs(v) < 1e-6:
                self.bias_acc.append(gz)
            if len(self.bias_acc) >= BIAS_SAMPLES:
                self.bias = sum(self.bias_acc) / len(self.bias_acc)
                log('gyro z bias %.4f rad/s (from %d standstill frames)' % (self.bias, len(self.bias_acc)))
        # An Ackermann car cannot turn while stopped: report zero yaw rate at v == 0 (as the old
        # node did) so the EKF heading does not drift while parked.
        wz = 0.0 if abs(v) < 1e-6 else -(gz - (self.bias or 0.0))
        w_odom = x2 if self.mode == 'yaw_rate' else wz
        stamp = self.get_clock().now().to_msg()

        o = Odometry()
        o.header.stamp = stamp
        o.header.frame_id = 'odom'
        o.child_frame_id = 'base_link'
        o.pose.pose.orientation.w = 1.0
        o.pose.covariance[0] = o.pose.covariance[7] = o.pose.covariance[35] = 1e6  # pose unused
        o.twist.twist.linear.x = v
        o.twist.twist.angular.z = w_odom
        o.twist.covariance[0] = 0.01
        o.twist.covariance[7] = 0.001
        o.twist.covariance[35] = 0.1
        self.odom_pub.publish(o)

        m = Imu()
        m.header.stamp = stamp
        m.header.frame_id = 'imu_link'
        m.orientation_covariance[0] = -1.0
        m.angular_velocity.x = gx
        m.angular_velocity.y = gy
        m.angular_velocity.z = wz
        m.angular_velocity_covariance[8] = 0.0004
        m.linear_acceleration.x = ax
        m.linear_acceleration.y = ay
        m.linear_acceleration.z = az
        self.imu_pub.publish(m)

    def report(self):
        if self.frames or self.parser.dropped:
            log('%d frames / 10 s, %d bytes dropped' % (self.frames, self.parser.dropped))
        self.frames = 0
        self.parser.dropped = 0

    def shutdown(self):
        for _ in range(3):
            self.send(0.0, 0.0)
            time.sleep(0.03)
        self.close('shutdown')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('port')
    ap.add_argument('--mode', choices=('steer_angle', 'yaw_rate'), default='steer_angle')
    ap.add_argument('--wheelbase', type=float, default=0.15)
    ap.add_argument('--steer-gain', type=float,
                    default=float(os.environ.get('AGV_STEER_GAIN', '1.0')))
    ap.add_argument('--max-steer', type=float, default=0.6)
    ap.add_argument('--cmd-timeout', type=float, default=0.5)
    args, _ = ap.parse_known_args(remove_ros_args(sys.argv)[1:])
    rclpy.init()
    node = AgvBase(args)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # launch may signal again while we stop: never skip the zero command / port close
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        node.shutdown()
        try:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()
