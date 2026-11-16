"""Raspberry Pi health for the dashboard: CPU temperature / load / memory / disk / Wi-Fi /
under-voltage. Read from /proc and /sys (visible inside the container: host network and kernel).
Sampled every SAMPLE_S in a background thread; snapshot() is cheap."""
import os
import shutil
import threading
import time

SAMPLE_S = 2.0
THROTTLE_FILE = '/sys/devices/platform/soc/soc:firmware/get_throttled'
# get_throttled bits (Raspberry Pi firmware)
THROTTLE_BITS = {
    0: 'undervolt_now', 1: 'freq_capped_now', 2: 'throttled_now', 3: 'temp_limit_now',
    16: 'undervolt_since_boot', 17: 'freq_capped_since_boot', 18: 'throttled_since_boot',
    19: 'temp_limit_since_boot',
}


def _read(path):
    try:
        with open(path) as f:
            return f.read()
    except Exception:
        return None


def _cpu_times():
    s = _read('/proc/stat')
    if not s:
        return None
    vals = [int(x) for x in s.split('\n', 1)[0].split()[1:]]
    idle = vals[3] + (vals[4] if len(vals) > 4 else 0)
    return sum(vals), idle


class SysMonitor(object):
    def __init__(self):
        self._lock = threading.Lock()
        self._snap = {}
        self._prev_cpu = _cpu_times()

    def start(self):
        threading.Thread(target=self._loop, name='sys-monitor', daemon=True).start()

    def snapshot(self):
        with self._lock:
            return dict(self._snap)

    def _loop(self):
        while True:
            try:
                snap = self._sample()
                with self._lock:
                    self._snap = snap
            except Exception:
                pass
            time.sleep(SAMPLE_S)

    def _sample(self):
        out = {'t': round(time.time(), 1)}
        t = _read('/sys/class/thermal/thermal_zone0/temp')
        out['cpu_temp'] = round(int(t) / 1000.0, 1) if t and t.strip().isdigit() else None

        cur = _cpu_times()
        if cur and self._prev_cpu:
            dt, di = cur[0] - self._prev_cpu[0], cur[1] - self._prev_cpu[1]
            out['cpu_pct'] = round(100.0 * (1 - di / dt), 1) if dt > 0 else None
        self._prev_cpu = cur
        la = _read('/proc/loadavg')
        out['load'] = [float(x) for x in la.split()[:3]] if la else None
        out['cores'] = os.cpu_count()

        mem = {}
        for line in (_read('/proc/meminfo') or '').splitlines():
            k, _, v = line.partition(':')
            if k in ('MemTotal', 'MemAvailable'):
                mem[k] = int(v.split()[0]) * 1024
        if 'MemTotal' in mem:
            out['mem_total'] = mem['MemTotal']
            out['mem_used'] = mem['MemTotal'] - mem.get('MemAvailable', 0)

        try:
            du = shutil.disk_usage('/')
            out['disk_total'], out['disk_free'] = du.total, du.free
        except Exception:
            pass

        out['wifi'] = None
        for line in (_read('/proc/net/wireless') or '').splitlines()[2:]:
            parts = line.split()
            if len(parts) >= 4 and parts[0].rstrip(':').startswith('wl'):
                try:
                    out['wifi'] = {'iface': parts[0].rstrip(':'),
                                   'quality': float(parts[2].rstrip('.')),
                                   'level_dbm': float(parts[3].rstrip('.'))}
                except ValueError:
                    pass
                break

        thr = _read(THROTTLE_FILE)
        flags = {}
        if thr is not None:
            try:
                v = int(thr.strip(), 16) if thr.strip().startswith('0x') else int(thr.strip(), 16)
                for bit, name in THROTTLE_BITS.items():
                    flags[name] = bool(v >> bit & 1)
                out['throttled_raw'] = hex(v)
            except ValueError:
                pass
        out['power'] = flags or None

        up = _read('/proc/uptime')
        out['uptime_s'] = int(float(up.split()[0])) if up else None
        return out
