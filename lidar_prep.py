#!/usr/bin/env python3
"""Put the RPLidar into a known state before the ROS driver starts.

The vendor driver starts the motor and asks for a scan almost at once; on these units the first
samples can take ~2 s to arrive, right at the driver's timeout, so it often fails with
'Can not start scan' / OPERATION_TIMEOUT. A driver killed mid-scan can also leave the lidar
streaming. So: STOP, RESET, then spin the motor up for a couple of seconds and hand over.

Usage: lidar_prep.py /dev/ttyUSBx      (always exits 0; problems are only printed)
"""
import sys
import time

try:
    import serial
except ImportError:
    print('lidar_prep: pyserial missing, skipping')
    sys.exit(0)

STOP, RESET = b'\xa5\x25', b'\xa5\x40'


def main(dev):
    try:
        s = serial.Serial(dev, 115200, timeout=0.5)
    except Exception as e:  # noqa
        print('lidar_prep: cannot open %s: %s' % (dev, e))
        return
    try:
        s.write(STOP)
        time.sleep(0.05)
        s.write(RESET)
        time.sleep(2.0)               # firmware reboot banner
        s.reset_input_buffer()
        s.dtr = False                 # DTR inactive = motor on (A-series USB adapter)
        time.sleep(2.0)               # let the motor reach speed before the driver takes over
        s.reset_input_buffer()
        print('lidar_prep: %s reset, motor spun up' % dev)
    except Exception as e:  # noqa
        print('lidar_prep: %s: %s' % (dev, e))
    finally:
        try:
            s.close()                 # closing leaves DTR inactive, so the motor keeps spinning
        except Exception:
            pass


if __name__ == '__main__':
    main(sys.argv[1] if len(sys.argv) > 1 else '/dev/ttyUSB0')
