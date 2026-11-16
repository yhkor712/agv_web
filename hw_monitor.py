"""USB serial device monitor: which adapter is the lidar, which is the base board.

Every second /dev/ttyUSB* and /dev/ttyACM* are scanned. A device that appears (or is re-plugged:
new inode) is identified once and then given a role:
  * base board : found *passively* - it streams 34-byte frames (0x0A + 8 plausible floats) at
                 ~20 Hz on its own, so nothing is sent to it;
  * lidar      : only if no base frames were seen - RPLidar GET_INFO (0xA5 0x50) gets a reply.
                 (The base board ignores 0xA5 packets: its commands start with 0xA0.)
  * unknown    : neither (e.g. a base board whose ESP32 did not boot); retried every 10 s.

Drivers never open /dev/ttyUSBx directly: they open the stable links LINK_DIR/lidar and
LINK_DIR/base, which this monitor points at the identified device (and removes when the role is
gone). Re-plugging, swapped numbers or a single connected device are therefore all handled, and
an unidentified adapter is never driven as lidar or base.
"""
import glob
import math
import os
import struct
import threading
import time

LINK_DIR = '/tmp/agv-dev'
ROLES = ('lidar', 'base')
ROLE_LABEL = {'lidar': u'光達', 'base': u'下控板'}
SCAN_PERIOD = 1.0
UNKNOWN_RETRY_S = 10.0
BASE_LISTEN_S = 0.7
BASE_MIN_FRAMES = 3


def link_path(role):
    return os.path.join(LINK_DIR, role)


def _read(path):
    try:
        with open(path) as f:
            return f.read().strip()
    except Exception:
        return ''


def _usb_info(dev):
    """vendor/product/serial and the USB port path (e.g. 1-1.3) from sysfs."""
    name = os.path.basename(dev)
    try:
        intf = os.path.realpath('/sys/class/tty/%s/device' % name)
        usb = os.path.dirname(intf)
        if not os.path.exists(os.path.join(usb, 'idVendor')):
            usb = os.path.dirname(usb)
        return {
            'vendor_id': _read(os.path.join(usb, 'idVendor')),
            'product_id': _read(os.path.join(usb, 'idProduct')),
            'product': _read(os.path.join(usb, 'product')),
            'serial': _read(os.path.join(usb, 'serial')),
            'usb_port': os.path.basename(usb),
        }
    except Exception:
        return {}


def _base_frames(data):
    """Number of valid base-board frames in data (same checks as agv_base.FrameParser)."""
    limits = (5.0, 5.0, 50.0, 50.0, 50.0, 200.0, 200.0, 200.0)
    n, i = 0, 0
    while i + 34 <= len(data):
        if data[i] == 0x0A:
            vals = struct.unpack('<8f', bytes(data[i + 1:i + 33]))
            if all(math.isfinite(x) and abs(x) <= lim for x, lim in zip(vals, limits)):
                n += 1
                i += 34
                continue
        i += 1
    return n


def probe(dev):
    """'base' | 'lidar' | 'unknown' | 'error:<msg>'."""
    try:
        import serial
    except ImportError:
        return 'error:pyserial missing'
    try:
        s = serial.Serial()
        s.port, s.baudrate, s.timeout = dev, 115200, 0.05
        s.open()
    except Exception as e:  # noqa
        return 'error:%s' % e
    try:
        s.reset_input_buffer()
        data = bytearray()
        t_end = time.monotonic() + BASE_LISTEN_S
        while time.monotonic() < t_end:
            data += s.read(512)
        if _base_frames(data) >= BASE_MIN_FRAMES:
            return 'base'
    except Exception as e:  # noqa
        return 'error:%s' % e
    finally:
        try:
            s.close()
        except Exception:
            pass
    from process_manager import _probe_rplidar   # GET_INFO (STOP first; RESET on the retry)
    if _probe_rplidar(dev) or _probe_rplidar(dev, reset=True):
        return 'lidar'
    return 'unknown'


class HwMonitor(object):
    def __init__(self, log_fn):
        self._log = log_fn
        self._lock = threading.Lock()
        self._devs = {}                 # path -> info dict
        self._roles = dict((r, None) for r in ROLES)
        self._force = False
        try:
            os.makedirs(LINK_DIR, exist_ok=True)
            for r in ROLES:             # stale links from a previous run
                if os.path.islink(link_path(r)):
                    os.remove(link_path(r))
        except Exception as e:  # noqa
            self._log('error', 'server', u'無法建立 %s: %s' % (LINK_DIR, e))

    def start(self):
        threading.Thread(target=self._loop, name='hw-monitor', daemon=True).start()

    # ------------------------------------------------------------------ public
    def status(self):
        with self._lock:
            roles = {}
            for r in ROLES:
                p = self._roles[r]
                d = self._devs.get(p) if p else None
                roles[r] = {'dev': p, 'since': d['since'] if d else None, 'link': link_path(r)}
            devices = [dict((k, v) for k, v in d.items() if k != 'ino' and not k.startswith('_'))
                       for d in self._devs.values()]
        devices.sort(key=lambda d: d['path'])
        return {'roles': roles, 'devices': devices}

    def ports(self):
        """Launch arguments for the drivers: always the stable links."""
        return {'lidar': link_path('lidar'), 'base': link_path('base')}

    def rescan(self):
        """Forget 'unknown' results so those devices are probed again right away."""
        with self._lock:
            self._force = True

    # ------------------------------------------------------------------ loop
    def _loop(self):
        while True:
            try:
                self._scan()
                self._identify()
            except Exception as e:  # noqa
                self._log('error', 'server', u'硬體監控錯誤: %s' % e)
            time.sleep(SCAN_PERIOD)

    def _scan(self):
        found = {}
        for p in sorted(glob.glob('/dev/ttyUSB*') + glob.glob('/dev/ttyACM*')):
            try:
                found[p] = os.stat(p).st_ino
            except OSError:
                pass
        gone, new = [], []
        with self._lock:
            for p, d in list(self._devs.items()):
                if found.get(p) != d['ino']:        # removed, or re-plugged under the same name
                    gone.append(d)
                    del self._devs[p]
                    if d['role'] in ROLES and self._roles[d['role']] == p:
                        self._roles[d['role']] = None
            for p, ino in found.items():
                if p not in self._devs:
                    info = {'path': p, 'ino': ino, 'since': round(time.time(), 1), 'role': None,
                            'state': 'probing', 'detail': ''}
                    info.update(_usb_info(p))
                    self._devs[p] = info
                    new.append(p)
        for d in gone:
            if d['role'] in ROLES:
                self._log('warn', 'server', u'%s已拔除 (%s)' % (ROLE_LABEL[d['role']], d['path']))
            else:
                self._log('info', 'server', u'序列埠裝置已移除 (%s)' % d['path'])
        for p in new:
            self._log('info', 'server', u'偵測到序列埠裝置 %s，辨識中…' % p)
        if gone:
            self._update_links()

    def _identify(self):
        now = time.monotonic()
        with self._lock:
            force, self._force = self._force, False
            todo = [p for p, d in self._devs.items()
                    if d['role'] is None and (d['state'] == 'probing' or force
                                              or now - d.get('_probed', 0) > UNKNOWN_RETRY_S)]
        for p in todo:
            res = probe(p)
            with self._lock:
                d = self._devs.get(p)
                if d is None:
                    continue
                d['_probed'] = time.monotonic()
                was = d['state']
                role = res if res in ROLES else None
                if role and self._roles[role] is not None and self._roles[role] != p:
                    d['state'], d['detail'] = 'unknown', u'與 %s 重複' % self._roles[role]
                    role = None
                elif role:
                    d['role'], d['state'], d['detail'] = role, 'ok', ''
                    self._roles[role] = p
                else:
                    d['state'] = 'unknown'
                    d['detail'] = res[6:] if res.startswith('error:') else u'沒有光達回應，也沒有下控板資料'
            if role:
                self._log('info', 'server', u'%s：%s' % (ROLE_LABEL[role], p))
                self._update_links()
            elif was == 'probing':
                self._log('warn', 'server', u'無法辨識 %s（%s）— 若是下控板，可能未上電或未啟動'
                          % (p, d['detail']))

    def _update_links(self):
        with self._lock:
            roles = dict(self._roles)
        for r, dev in roles.items():
            lp = link_path(r)
            try:
                cur = os.readlink(lp) if os.path.islink(lp) else None
                if dev is None:
                    if cur is not None:
                        os.remove(lp)
                elif cur != dev:
                    tmp = lp + '.tmp'
                    if os.path.lexists(tmp):
                        os.remove(tmp)
                    os.symlink(dev, tmp)
                    os.replace(tmp, lp)
            except Exception as e:  # noqa
                self._log('error', 'server', u'更新 %s 連結失敗: %s' % (lp, e))
