"""Start/stop named ROS launch profiles as process groups and capture their output.

ROS 2 Humble (Docker image, see docker/). Each profile runs as `bash -c "<source ROS>; exec <cmd>"`
in its own session (start_new_session=True) so the whole tree can be signalled via its process
group.

Start/stop requests are asynchronous: request_start()/request_stop() return at once and a single
worker thread executes the operations in order. status() reports a per-profile `phase`
(stopped | starting | running | stopping) and `last_error`.
"""
import collections
import json
import os
import queue
import re
import signal
import subprocess
import threading
import time

HOME = os.path.expanduser('~')

# Same as run.sh. Everything (Nav2, slam_toolbox, robot_localization) comes from apt; the panel's
# own drivers are plain Python scripts, so there is no colcon workspace to source.
ROS_SETUP_FILES = ['/opt/ros/humble/setup.bash']

SERIAL_DEVICES = ['/dev/ttyUSB0', '/dev/ttyUSB1']
_LAUNCH_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'launch')
# Meaning of the 2nd base-board command float: steer_angle | yaw_rate (see agv_base.py).
BASE_MODE = os.environ.get('AGV_BASE_MODE', 'steer_angle')
_HW_ARGS = (' lidar_port:={lidar} base_port:={base} base_mode:=' + BASE_MODE +
            ' steer_gain:={steer_gain} wheelbase:={wheelbase} max_steer:={max_steer}')

PROFILES = collections.OrderedDict([
    ('lidar', {
        # Lidar + base driver + EKF + static TFs (manual drive without Nav2).
        'label': u'手動模式（光達＋底盤）',
        'cmd': 'ros2 launch ' + os.path.join(_LAUNCH_DIR, 'manual_launch.py') + _HW_ARGS,
    }),
    ('mapping', {
        # Manual mode + slam_toolbox: drive around, the map grows, save it from the panel.
        'label': u'建圖模式',
        'cmd': 'ros2 launch ' + os.path.join(_LAUNCH_DIR, 'mapping_launch.py') + _HW_ARGS,
    }),
    ('nav', {
        # Manual-mode hardware + map_server/AMCL + Nav2 with the map selected in the panel.
        'label': u'導航模式',
        'cmd': 'ros2 launch ' + os.path.join(_LAUNCH_DIR, 'nav_launch.py') + _HW_ARGS
               + ' params_file:={params}',
    }),
])

# Fallback when detection fails and nothing was ever detected (the original car's wiring).
DEFAULT_PORTS = {'lidar': '/dev/ttyUSB0', 'base': '/dev/ttyUSB1'}
_PORTS_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), '.agv_ports.json')


def _load_ports():
    """Last successfully detected ports (survives server restarts), or None."""
    try:
        with open(_PORTS_FILE) as f:
            p = json.load(f)
        if p.get('lidar') and p.get('base'):
            return {'lidar': p['lidar'], 'base': p['base']}
    except Exception:
        pass
    return None


def _save_ports(ports):
    try:
        with open(_PORTS_FILE, 'w') as f:
            json.dump(ports, f)
    except Exception:
        pass


def _probe_rplidar(dev, reset=False):
    """True if an RPLidar answers GET_INFO (0xA5 0x50) on dev at 115200 baud.

    Sends STOP first (a lidar left streaming by a killed driver buries the reply), and with
    reset=True also RESET + 2 s for the firmware to reboot. Safe to send to the base board: its
    drive packets start with 0xA0, so 0xA5 commands are ignored there."""
    try:
        import serial  # pyserial (system package on the Pi)
    except ImportError:
        return None
    s = None
    try:
        s = serial.Serial(dev, 115200, timeout=0.5)
        s.write(b'\xa5\x25')            # STOP
        time.sleep(0.1)
        if reset:
            s.write(b'\xa5\x40')        # RESET
            time.sleep(2.0)
        s.reset_input_buffer()
        s.write(b'\xa5\x50')            # GET_INFO
        time.sleep(0.25)
        reply = s.read(27)
        return reply[:2] == b'\xa5\x5a' and len(reply) >= 7 and reply[2] == 0x14
    except Exception:
        return None
    finally:
        if s is not None:
            try:
                s.close()
            except Exception:
                pass

# Escalation timeline for stop (seconds since SIGINT): SIGTERM at 5 s, SIGKILL at 10 s.
SIGTERM_AFTER = 5.0
SIGKILL_AFTER = 10.0
# After the pre-stop hook (E-STOP routine for nav) wait this long before signalling.
PRE_STOP_SETTLE = 0.3
# After spawning, watch this long for an immediate exit (reported as last_error).
START_CHECK_S = 2.0

# Per-process log rate cap (lines per second); excess is summarised.
LOG_LINES_PER_SEC = 40
MAX_LINE_LEN = 2000

_ANSI_RE = re.compile(r'\x1b\[[0-9;?]*[A-Za-z]')
_LEVEL_RE = re.compile(r'\[(DEBUG|INFO|WARN|WARNING|ERROR|FATAL)\]')
_ERRORISH_RE = re.compile(r'Traceback|Exception|^\s*\w*Error\b|process has died|exited with failure')


def classify_line(text):
    m = _LEVEL_RE.search(text)
    if m:
        lv = m.group(1)
        if lv in ('WARN', 'WARNING'):
            return 'warn'
        if lv in ('ERROR', 'FATAL'):
            return 'error'
        return 'info'
    if _ERRORISH_RE.search(text):
        return 'error'
    return 'info'


def _group_alive(pgid):
    try:
        os.killpg(pgid, 0)
        return True
    except ProcessLookupError:
        return False
    except PermissionError:
        return True
    except OSError:
        return False


def _signal_group(pgid, sig):
    try:
        os.killpg(pgid, sig)
        return True
    except OSError:
        return False


def _read_cmdline(pid):
    try:
        with open('/proc/%d/cmdline' % pid, 'rb') as f:
            return f.read().replace(b'\0', b' ').decode('utf-8', 'replace').strip()
    except OSError:
        return ''


def _proc_pgid(pid):
    try:
        return os.getpgid(pid)
    except OSError:
        return None


class _Proc(object):
    def __init__(self, name, popen):
        self.name = name
        self.popen = popen
        self.pid = popen.pid
        self.pgid = popen.pid  # start_new_session => pgid == pid
        self.since = time.time()
        self.exit_code = None
        self.stopping = False

    def leader_alive(self):
        return self.popen.poll() is None

    def alive(self):
        return self.leader_alive() or _group_alive(self.pgid)


class ProcessManager(object):
    def __init__(self, log_fn, domain_id, state_file=None):
        """log_fn(level, source, text)."""
        self._log = log_fn
        self._domain_id = int(domain_id)
        self._state_file = state_file
        self._lock = threading.RLock()      # protects _procs / _intent / _busy / _last_error
        self._op_lock = threading.Lock()    # held while an operation (or shutdown) runs
        self._procs = {}                    # name -> _Proc (current or last)
        self._intent = {}                   # name -> 'start'|'stop' requested, not yet begun
        self._busy = {}                     # name -> 'starting'|'stopping' while being worked on
        self._last_error = dict((n, None) for n in PROFILES)
        self._closing = False
        self._ops = queue.Queue()
        # Hooks (set by the server):
        #   pre_stop(name) -> bool : called before signalling a running profile; True = it did
        #                            something (then wait PRE_STOP_SETTLE before signalling)
        #   on_exit(name)          : called once a profile's process group has gone
        self.pre_stop = None
        self.on_exit = None
        self.hw = None          # hw_monitor.HwMonitor (set by the server): stable device links
        self.settings = None    # config_store.ConfigStore (set by the server): vehicle / nav params
        threading.Thread(target=self._worker, name='proc-ops', daemon=True).start()

    # ------------------------------------------------------------------ public
    @staticmethod
    def profile_names():
        return list(PROFILES.keys())

    @staticmethod
    def profile_info():
        return dict((k, {'label': v['label'], 'command': v['cmd']}) for k, v in PROFILES.items())

    def _phase_locked(self, name, running):
        intent = self._intent.get(name)
        if intent == 'start':
            return 'starting'
        if intent == 'stop':
            return 'stopping'
        busy = self._busy.get(name)
        if busy:
            return busy
        return 'running' if running else 'stopped'

    def status(self):
        out = {}
        with self._lock:
            for name in PROFILES:
                p = self._procs.get(name)
                running = p is not None and p.alive()
                out[name] = {
                    'running': running,
                    'pid': p.pid if running else None,
                    'since': round(p.since, 3) if running else None,
                    'exit_code': None if (running or p is None) else p.exit_code,
                    'phase': self._phase_locked(name, running),
                    'last_error': self._last_error.get(name),
                }
        return out

    def is_running(self, name):
        with self._lock:
            p = self._procs.get(name)
            return p is not None and p.alive()

    def request_start(self, name):
        """Queue a start. Returns (ok, message) immediately. Raises KeyError for unknown profile."""
        if name not in PROFILES:
            raise KeyError(name)
        with self._lock:
            if self._closing:
                return False, u'伺服器關閉中'
            phase = self._phase_locked(name, self.is_running(name))
            if phase == 'starting':
                return True, u'啟動中…'
            if phase == 'running':
                return True, u'%s 已在執行中' % name
            self._intent[name] = 'start'
            self._last_error[name] = None
            self._ops.put(('start', name))
        return True, u'啟動中…'

    def request_stop(self, name):
        """Queue a stop. Returns (ok, message) immediately. Raises KeyError for unknown profile."""
        if name not in PROFILES:
            raise KeyError(name)
        with self._lock:
            if self._closing:
                return False, u'伺服器關閉中'
            phase = self._phase_locked(name, self.is_running(name))
            if phase == 'stopping':
                return True, u'停止中…'
            if phase == 'stopped':
                return True, u'%s 未在執行' % name
            self._intent[name] = 'stop'
            self._ops.put(('stop', name))
        return True, u'停止中…'

    def shutdown(self, wait_s=25.0):
        """Server shutdown: refuse new operations, wait for the running one (op lock), then stop
        every running profile in parallel (pre-stop hook first, e.g. E-STOP for nav)."""
        with self._lock:
            self._closing = True
            self._intent.clear()
        got = self._op_lock.acquire(timeout=wait_s)
        if not got:
            self._log('warn', 'server', u'等待進行中的啟動/停止操作逾時，直接停止所有程序')
        try:
            with self._lock:
                procs = [p for p in self._procs.values() if p.alive()]
                for p in procs:
                    self._busy[p.name] = 'stopping'
            if not procs:
                return
            settle = False
            for p in procs:
                settle = self._run_pre_stop(p.name) or settle
            if settle:
                time.sleep(PRE_STOP_SETTLE)
            t0 = time.monotonic()
            for p in procs:
                p.stopping = True
                self._log('info', 'server', u'停止 %s (SIGINT → pgid %d)' % (p.name, p.pgid))
                _signal_group(p.pgid, signal.SIGINT)
            self._escalate(procs, t0)
            self._save_state()
        finally:
            if got:
                self._op_lock.release()

    def cleanup_orphans(self):
        """Stop process groups left over from a previous server instance (crash / SIGKILL)."""
        if not self._state_file or not os.path.exists(self._state_file):
            return
        try:
            with open(self._state_file) as f:
                data = json.load(f)
        except Exception:
            data = {}
        groups = []
        for name, info in (data or {}).items():
            pgid = info.get('pgid') if isinstance(info, dict) else None
            if not isinstance(pgid, int) or pgid <= 1 or not _group_alive(pgid):
                continue
            # Only kill groups that still look like ours.
            members = [pid for pid in self._all_pids() if _proc_pgid(pid) == pgid]
            if any(('ros2' in _read_cmdline(pid) or 'rplidar' in _read_cmdline(pid)) for pid in members):
                groups.append((name, pgid))
        for name, pgid in groups:
            self._log('warn', 'server', u'發現上次遺留的 %s 程序群組 (pgid %d)，正在停止' % (name, pgid))
            _signal_group(pgid, signal.SIGINT)
        t0 = time.monotonic()
        while groups and time.monotonic() - t0 < SIGKILL_AFTER:
            if not any(_group_alive(g) for _, g in groups):
                break
            if time.monotonic() - t0 > SIGTERM_AFTER:
                for _, g in groups:
                    _signal_group(g, signal.SIGTERM)
            time.sleep(0.2)
        for _, g in groups:
            if _group_alive(g):
                _signal_group(g, signal.SIGKILL)
        try:
            os.remove(self._state_file)
        except OSError:
            pass

    # ----------------------------------------------------------------- private
    def _worker(self):
        while True:
            op, name = self._ops.get()
            with self._op_lock:
                with self._lock:
                    if self._closing or self._intent.get(name) != op:
                        continue  # superseded by a later request (or shutting down)
                    del self._intent[name]
                    self._busy[name] = 'starting' if op == 'start' else 'stopping'
                try:
                    if op == 'start':
                        success, msg = self._start_locked(name)
                    else:
                        success, msg = self._stop_locked(name)
                except Exception as e:  # noqa
                    success, msg = False, u'%s 操作失敗: %s' % (name, e)
                    self._log('error', 'server', msg)
                finally:
                    with self._lock:
                        self._busy.pop(name, None)
                if not success:
                    with self._lock:
                        self._last_error[name] = msg

    def _start_locked(self, name):
        for other in PROFILES:
            if other != name and self.is_running(other):
                self._log('info', 'server', u'啟動 %s 前先停止 %s' % (name, other))
                with self._lock:
                    self._busy[other] = 'stopping'
                try:
                    ok, msg = self._stop_locked(other)
                finally:
                    with self._lock:
                        self._busy.pop(other, None)
                if not ok:
                    with self._lock:
                        self._last_error[other] = msg
                    return False, u'無法啟動 %s：%s' % (name, msg)
        external = self._warn_external()
        if self.hw is not None:
            # drivers open the stable links kept up to date by hw_monitor (hot-plug safe;
            # a missing device just means the driver waits for its link to appear)
            ports = self.hw.ports()
            roles = self.hw.status()['roles']
            self._log('info', 'server', u'序列埠：光達 %s、下控板 %s' % (
                roles['lidar']['dev'] or u'未連接（接上後會自動連線）',
                roles['base']['dev'] or u'未連接（接上後會自動連線）'))
        else:
            self._chmod_serial()
            ports = self._detect_ports(skip_probe=external)
        params = ''
        cfg = self.settings.all() if self.settings is not None else {}
        if name == 'nav':
            import maps  # local module; writes Nav2 params pointing at the selected map
            params = maps.nav_params_file(cfg)
            self._log('info', 'server', u'導航地圖：%s（速度 %.2f m/s，最小轉彎半徑 %.2f m）' % (
                maps.selected(), cfg.get('nav_speed', 0), cfg.get('min_turn_radius', 0)))
        cmd = PROFILES[name]['cmd'].format(
            lidar=ports['lidar'], base=ports['base'], params=params,
            steer_gain=cfg.get('steer_gain', 0.52), wheelbase=cfg.get('wheelbase', 0.15),
            max_steer=cfg.get('max_steer', 0.6))
        try:
            p = self._spawn(name, cmd)
        except Exception as e:  # noqa
            self._log('error', 'server', u'無法啟動 %s: %s' % (name, e))
            return False, u'無法啟動 %s: %s' % (name, e)
        with self._lock:
            self._procs[name] = p
        self._save_state()
        self._log('info', 'server', u'%s 已啟動 (pid %d)' % (name, p.pid))
        # stay in 'starting' briefly so an immediate failure is reported as last_error
        t0 = time.monotonic()
        while time.monotonic() - t0 < START_CHECK_S:
            if not p.leader_alive():
                code = p.popen.poll()
                return False, u'%s 啟動後立即結束 (exit code %s)' % (name, code)
            with self._lock:
                if self._intent.get(name) == 'stop':
                    break  # a stop is queued: let it run
            time.sleep(0.1)
        return True, u'%s 已啟動 (pid %d)' % (name, p.pid)

    def _run_pre_stop(self, name):
        if self.pre_stop is None:
            return False
        try:
            return bool(self.pre_stop(name))
        except Exception as e:  # noqa
            self._log('error', 'server', u'%s 停止前處理失敗: %s' % (name, e))
            return False

    def _stop_locked(self, name):
        with self._lock:
            p = self._procs.get(name)
        if p is None or not p.alive():
            return True, u'%s 未在執行' % name
        if self._run_pre_stop(name):
            time.sleep(PRE_STOP_SETTLE)
        p.stopping = True
        self._log('info', 'server', u'停止 %s (SIGINT → pgid %d)' % (name, p.pgid))
        t0 = time.monotonic()
        _signal_group(p.pgid, signal.SIGINT)
        ok = self._escalate([p], t0)
        self._save_state()
        if ok:
            self._log('info', 'server', u'%s 已停止 (%.1f s)' % (name, time.monotonic() - t0))
            return True, u'%s 已停止 (%.1f s)' % (name, time.monotonic() - t0)
        self._log('error', 'server', u'%s 無法完全停止' % name)
        return False, u'%s 無法完全停止' % name

    def _escalate(self, procs, t0):
        sent_term = False
        sent_kill = False
        while True:
            alive = [p for p in procs if p.alive()]
            if not alive:
                return True
            el = time.monotonic() - t0
            if el >= SIGKILL_AFTER and not sent_kill:
                for p in alive:
                    self._log('warn', 'server', u'%s 10 秒內未結束，送出 SIGKILL' % p.name)
                    _signal_group(p.pgid, signal.SIGKILL)
                sent_kill = True
            elif el >= SIGTERM_AFTER and not sent_term:
                for p in alive:
                    self._log('warn', 'server', u'%s 5 秒內未結束，送出 SIGTERM' % p.name)
                    _signal_group(p.pgid, signal.SIGTERM)
                sent_term = True
            if sent_kill and el >= SIGKILL_AFTER + 3.0:
                return False
            time.sleep(0.1)

    @staticmethod
    def _env_already_sourced():
        """True if the inherited environment (run.sh) already has the ROS workspaces.
        Sourcing the setup files takes several seconds on the Pi, so skip it if possible."""
        app = os.environ.get('AMENT_PREFIX_PATH', '')
        return '/opt/ros/humble' in app

    def _build_script(self, cmd):
        parts = []
        if not self._env_already_sourced():
            for f in ROS_SETUP_FILES:
                parts.append('[ -f "%s" ] && source "%s"' % (f, f))
        parts.append('export ROS_DOMAIN_ID=%d' % self._domain_id)
        stdbuf = 'stdbuf -oL -eL ' if os.path.exists('/usr/bin/stdbuf') else ''
        parts.append('exec %s%s' % (stdbuf, cmd))
        return '\n'.join(parts)

    def running_since(self, name):
        """Monotonic-ish start time (time.time()) of a running profile, else None."""
        with self._lock:
            p = self._procs.get(name)
            if p is None or not p.alive():
                return None
            return getattr(p, 'started', None) or getattr(p, 'since', None)

    def signal_member(self, name, needle, sig=signal.SIGINT):
        """Send `sig` to processes of profile `name`'s group whose cmdline contains `needle`
        (e.g. restart one node of a launch that has respawn=True). Returns the pids signalled."""
        with self._lock:
            p = self._procs.get(name)
            pgid = p.pgid if (p is not None and p.alive()) else None
        if pgid is None:
            return []
        hit = []
        for pid in self._all_pids():
            try:
                if _proc_pgid(pid) != pgid:
                    continue
                cl = _read_cmdline(pid)
                # the launch process itself also mentions node names in its args: skip it
                if needle in cl and 'ros2 launch' not in cl and not cl.startswith('bash'):
                    os.kill(pid, sig)
                    hit.append(pid)
            except Exception:
                pass
        return hit

    def _detect_ports(self, skip_probe=False):
        """Find which serial port is the RPLidar; the other one is the base board.

        Wiring differs between cars (the same SD card moves between them), so probe on every
        start. Profiles are mutually exclusive and stopped before this runs, so the ports are free
        unless an external process holds them (then skip the probe and reuse the last result)."""
        devs = [d for d in SERIAL_DEVICES if os.path.exists(d)]
        last = getattr(self, 'ports', None) or _load_ports() or dict(DEFAULT_PORTS)
        if skip_probe or len(devs) < 2:
            if len(devs) < 2:
                self._log('warn', 'server', u'只找到序列埠 %s，使用預設：光達 %s、底盤 %s'
                          % (' '.join(devs) or u'（無）', last['lidar'], last['base']))
            self.ports = last
            return last
        found = [d for d in devs if _probe_rplidar(d)]
        if not found:
            # a lidar wedged by a killed driver may only answer after a firmware reset
            found = [d for d in devs if _probe_rplidar(d, reset=True)]
        if len(found) == 1:
            lidar = found[0]
            base = [d for d in devs if d != lidar][0]
            ports = {'lidar': lidar, 'base': base}
            self._log('info', 'server', u'偵測序列埠：光達 %s、底盤 %s' % (lidar, base))
            _save_ports(ports)
        else:
            ports = last
            self._log('warn', 'server', u'無法自動辨識光達（%s），使用：光達 %s、底盤 %s'
                      % (u'沒有裝置回應' if not found else u'多個裝置回應',
                         ports['lidar'], ports['base']))
        self.ports = ports
        return ports

    def _spawn(self, name, cmd):
        env = dict(os.environ)
        env['ROS_DOMAIN_ID'] = str(self._domain_id)
        env['PYTHONUNBUFFERED'] = '1'
        env['RCUTILS_COLORIZED_OUTPUT'] = '0'
        env['RCUTILS_LOGGING_BUFFERED_STREAM'] = '1'
        popen = subprocess.Popen(
            ['bash', '-c', self._build_script(cmd)],
            stdin=subprocess.DEVNULL,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            start_new_session=True,
            cwd=HOME,
            env=env,
        )
        p = _Proc(name, popen)
        threading.Thread(target=self._reader, args=(p,), name='log-%s' % name, daemon=True).start()
        threading.Thread(target=self._waiter, args=(p,), name='wait-%s' % name, daemon=True).start()
        return p

    def _reader(self, p):
        window_start = time.monotonic()
        count = 0
        suppressed = 0
        stream = p.popen.stdout
        try:
            for raw in iter(stream.readline, b''):
                text = _ANSI_RE.sub('', raw.decode('utf-8', 'replace')).rstrip()
                if not text:
                    continue
                now = time.monotonic()
                if now - window_start >= 1.0:
                    if suppressed:
                        self._log('warn', p.name, u'(輸出過多，略過 %d 行)' % suppressed)
                    window_start = now
                    count = 0
                    suppressed = 0
                count += 1
                if count > LOG_LINES_PER_SEC:
                    suppressed += 1
                    continue
                if len(text) > MAX_LINE_LEN:
                    text = text[:MAX_LINE_LEN] + u' …'
                self._log(classify_line(text), p.name, text)
        except Exception as e:  # noqa
            self._log('warn', 'server', u'讀取 %s 輸出失敗: %s' % (p.name, e))
        finally:
            if suppressed:
                self._log('warn', p.name, u'(輸出過多，略過 %d 行)' % suppressed)
            try:
                stream.close()
            except Exception:
                pass

    def _waiter(self, p):
        code = p.popen.wait()
        p.exit_code = code
        # wait for the rest of the group to disappear before announcing
        t0 = time.monotonic()
        while _group_alive(p.pgid) and time.monotonic() - t0 < 15.0:
            time.sleep(0.2)
        level = 'info' if (p.stopping or code == 0) else 'error'
        self._log(level, 'server', u'%s 已結束 (exit code %s)' % (p.name, code))
        if not p.stopping:
            with self._lock:
                if self._procs.get(p.name) is p:
                    self._last_error[p.name] = u'%s 意外結束 (exit code %s)' % (p.name, code)
        self._save_state()
        if self.on_exit is not None:
            try:
                self.on_exit(p.name)
            except Exception as e:  # noqa
                self._log('warn', 'server', u'%s 結束處理失敗: %s' % (p.name, e))

    def _chmod_serial(self):
        devs = [d for d in SERIAL_DEVICES if os.path.exists(d)]
        if not devs:
            self._log('warn', 'server', u'找不到序列埠裝置 %s' % ' '.join(SERIAL_DEVICES))
            return
        # Already 666 (or otherwise rw for us)? Then the chmod would be a no-op: skip sudo, which
        # can take several seconds on a loaded Pi.
        if all(os.access(d, os.R_OK | os.W_OK) for d in devs):
            return
        p = None
        try:
            p = subprocess.Popen(['sudo', '-n', 'chmod', '666'] + devs, stdin=subprocess.DEVNULL,
                                 stdout=subprocess.PIPE, stderr=subprocess.PIPE)
            _, err = p.communicate(timeout=15)
            if p.returncode != 0:
                self._log('warn', 'server', u'chmod 序列埠失敗: %s' % err.decode('utf-8', 'replace').strip())
        except subprocess.TimeoutExpired:
            # sudo runs as root: we cannot kill it; let it finish in the background
            self._log('warn', 'server', u'sudo chmod 序列埠逾時 (15 s)，繼續啟動')
        except Exception as e:  # noqa
            self._log('warn', 'server', u'chmod 序列埠失敗: %s' % e)

    @staticmethod
    def _all_pids():
        out = []
        for d in os.listdir('/proc'):
            if d.isdigit():
                out.append(int(d))
        return out

    def _warn_external(self):
        """Warn if rplidar / serial nodes not started by us are running (they would hold the tty).
        Returns True if any were found."""
        found = False
        try:
            ours = set()
            with self._lock:
                for p in self._procs.values():
                    if p.alive():
                        ours.add(p.pgid)
            for pid in self._all_pids():
                cl = _read_cmdline(pid)
                if not cl or not any(k in cl for k in ('rplidar_py.py', 'agv_base.py',
                                                       'rplidar_node', 'serial_port_node')):
                    continue
                if cl.startswith('bash -c') or _proc_pgid(pid) in ours:
                    continue
                found = True
                self._log('warn', 'server', u'偵測到非本服務啟動的程序 (pid %d): %s — 序列埠可能被占用'
                          % (pid, cl[:160]))
        except Exception:
            pass
        return found

    def _save_state(self):
        if not self._state_file:
            return
        try:
            data = {}
            with self._lock:
                for name, p in self._procs.items():
                    if p.alive():
                        data[name] = {'pgid': p.pgid, 'pid': p.pid, 'since': p.since}
            if data:
                tmp = self._state_file + '.tmp'
                with open(tmp, 'w') as f:
                    json.dump(data, f)
                os.replace(tmp, self._state_file)
            elif os.path.exists(self._state_file):
                os.remove(self._state_file)
        except Exception:
            pass
