#!/usr/bin/env python3
"""AGV web control panel - Flask server (Python 3.10, ROS 2 Humble, runs in Docker).

Run via run.sh (sources /opt/ros/humble), or `python3 server.py` from an already-sourced shell.
Env: AGV_DOMAIN_ID (default 1), AGV_WEB_PORT (default 8080), AGV_WEB_HOST (default 0.0.0.0).
"""
import collections
import json
import logging
import math
import os
import queue
import signal
import socket
import sys
import threading
import time

# ROS_DOMAIN_ID must be set before rclpy is initialised (and is inherited by spawned processes).
try:
    DOMAIN_ID = int(os.environ.get('AGV_DOMAIN_ID', '1'))
except ValueError:
    DOMAIN_ID = 1
os.environ['ROS_DOMAIN_ID'] = str(DOMAIN_ID)

from flask import Flask, Response, jsonify, request, send_from_directory  # noqa: E402

from process_manager import ProcessManager  # noqa: E402
import maps  # noqa: E402
from ros_bridge import RosBridge, BridgeError, MANUAL_W_MAX  # noqa: E402
from hw_monitor import HwMonitor  # noqa: E402
from sys_monitor import SysMonitor  # noqa: E402
from config_store import ConfigStore, ConfigError  # noqa: E402
from safety import Safety  # noqa: E402

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
STATIC_DIR = os.path.join(BASE_DIR, 'static')
PORT = int(os.environ.get('AGV_WEB_PORT', '8080'))
HOST = os.environ.get('AGV_WEB_HOST', '0.0.0.0')

STATE_HZ = 5.0
SCAN_MAX_HZ = 5.0
PLAN_MIN_INTERVAL = 0.5
PING_INTERVAL = 15.0
LOG_RING = 500
LOG_ON_CONNECT = 100
CLIENT_QUEUE_MAX = 300
# SSE sockets: a send blocked this long (client gone, buffers full) aborts the stream, and
# TCP_USER_TIMEOUT drops a connection whose sent data stays unacknowledged this long.
SSE_SEND_TIMEOUT = 15.0
SSE_TCP_USER_TIMEOUT_MS = 20000
CLIENT_ID_MAX_LEN = 128
COORD_LIMIT = 10000.0
MAX_WAYPOINTS = 200


# ============================================================================ SSE hub
_CLOSE = object()


def sse_format(event, data):
    return 'event: %s\ndata: %s\n\n' % (event, json.dumps(data, separators=(',', ':'),
                                                         ensure_ascii=False, allow_nan=False))


class Hub(object):
    """Fan-out of SSE messages. Each client has its own bounded queue; a client that falls
    behind is disconnected (it reconnects and gets a fresh snapshot) instead of blocking others."""

    def __init__(self):
        self._lock = threading.Lock()
        self._clients = set()
        self._logs = collections.deque(maxlen=LOG_RING)

    def client_count(self):
        with self._lock:
            return len(self._clients)

    def add_client(self):
        q = queue.Queue(maxsize=CLIENT_QUEUE_MAX)
        with self._lock:
            self._clients.add(q)
        return q

    def remove_client(self, q):
        with self._lock:
            self._clients.discard(q)

    def broadcast_raw(self, msg):
        with self._lock:
            clients = list(self._clients)
        for q in clients:
            try:
                q.put_nowait(msg)
            except queue.Full:
                self.remove_client(q)
                try:
                    while True:
                        q.get_nowait()
                except queue.Empty:
                    pass
                try:
                    q.put_nowait(_CLOSE)
                except queue.Full:
                    pass

    def broadcast(self, event, data):
        self.broadcast_raw(sse_format(event, data))

    def log(self, level, source, text):
        entry = {'t': round(time.time(), 3), 'level': level, 'source': source, 'text': text}
        with self._lock:
            self._logs.append(entry)
        if source in ('server', 'ros'):
            try:
                sys.stdout.write('[%s] [%s] %s\n' % (level.upper(), source, text))
                sys.stdout.flush()
            except Exception:
                pass
        self.broadcast('log', entry)

    def recent_logs(self, n):
        with self._lock:
            return list(self._logs)[-n:]


hub = Hub()
pm = ProcessManager(hub.log, DOMAIN_ID, state_file=os.path.join(BASE_DIR, '.agv_procs.json'))
bridge = RosBridge(hub.log, DOMAIN_ID)
hw = HwMonitor(hub.log)
pm.hw = hw
sysmon = SysMonitor()
settings = ConfigStore(hub.log)
pm.settings = settings
safety = Safety(bridge, pm, hw, sysmon, hub.log)


def _apply_settings(values):
    bridge.manual_v_max = values['manual_speed']


_apply_settings(settings.all())
settings.on_change(_apply_settings)


def _pre_stop(name):
    """Before a profile that runs the base serial node is signalled (stop, switch, server
    shutdown): E-STOP routine (cancel all goals, 5 zero Twists over 0.5 s, blocking) so the base
    board gets a zero before its driver dies. ProcessManager then waits 0.3 s."""
    labels = {'nav': u'導航模式', 'lidar': u'手動模式', 'mapping': u'建圖模式'}
    if name not in labels:
        return False
    bridge.estop(reason=u'停止%s前緊急停止' % labels[name], wait=True)
    return True


LIDAR_STALL_S = 20.0   # running this long with no /scan -> restart the lidar driver
LIDAR_RETRY_S = 25.0   # min gap between restarts (launch respawn_delay is 5 s)


def lidar_watchdog():
    """The RPLidar driver sometimes logs 'Can not start scan' and then sits there alive but
    silent, so launch's respawn never fires. If a profile has run for LIDAR_STALL_S with no
    /scan, SIGINT just the rplidar_node (it stops its motor); respawn=True restarts it."""
    last_kick = 0.0
    while not _shutting_down.is_set():
        time.sleep(3.0)
        try:
            if bridge._scan_rate.hz() > 0:
                continue
            if hw.status()['roles']['lidar']['dev'] is None:
                continue        # no lidar connected: the driver is just waiting for its link
            now = time.time()
            for name in ('lidar', 'mapping', 'nav'):
                since = pm.running_since(name)
                if since is None or now - since < LIDAR_STALL_S or now - last_kick < LIDAR_RETRY_S:
                    continue
                pids = pm.signal_member(name, 'rplidar_py.py')
                if pids:
                    last_kick = now
                    hub.log('warn', 'server', u'光達 %d 秒沒有資料，重新啟動光達驅動 (pid %s)'
                            % (int(LIDAR_STALL_S), ', '.join(str(p) for p in pids)))
        except Exception as e:  # noqa
            hub.log('error', 'server', u'光達監看錯誤: %s' % e)


def _on_exit(name):
    if name == 'nav':
        bridge.nav_stopped()


pm.pre_stop = _pre_stop
pm.on_exit = _on_exit


def _env_float(name, default):
    try:
        return float(os.environ.get(name, default))
    except ValueError:
        return float(default)


def steer_geometry():
    """Steering geometry for the web controls (same values agv_base.py gets from the settings):
    the page turns a steering-stick position into the yaw rate that makes agv_base command that
    wheel angle. max_angle = largest real front-wheel angle = clamp sent to the board x gain."""
    c = settings.all()
    return {'wheelbase': c['wheelbase'], 'max_angle': round(c['max_steer'] * c['steer_gain'], 4),
            'v_min': 0.05}          # agv_base V_MIN_FOR_STEER


def config_payload():
    return {
        'ok': True,
        'message': '',
        'domain_id': DOMAIN_ID,
        'estop_epoch': bridge.estop_epoch(),
        'limits': {'manual_v': settings.get('manual_speed'), 'manual_w': MANUAL_W_MAX},
        'settings': settings.all(),
        'settings_schema': settings.schema(),
        'settings_groups': settings.groups(),
        'gears': settings.gears(),
        'steer': steer_geometry(),
        'profiles': pm.profile_names(),
        'profile_info': pm.profile_info(),
        'initial_pose_default': {'x': settings.get('initial_x'), 'y': settings.get('initial_y'),
                                 'yaw': settings.get('initial_yaw')},
    }


def state_payload():
    st = bridge.state()
    out = collections.OrderedDict()
    out['t'] = round(time.time(), 3)
    out['estop_epoch'] = st['estop_epoch']
    out['ros_ok'] = st['ros_ok']
    out['procs'] = pm.status()
    for k in ('pose', 'odom_pose', 'vel', 'nav', 'rates', 'manual'):
        out[k] = st[k]
    sf = safety.snapshot()
    out['drive'] = sf['drive']
    out['alerts'] = sf['alerts']
    out['stats'] = sf['stats']
    out['hw'] = hw.status()
    out['sys'] = sysmon.snapshot()
    out['clients'] = hub.client_count()
    return out


class _MapCache(object):
    def __init__(self):
        self.version = -1
        self.msg = None
        self.lock = threading.Lock()

    def get(self):
        ver = bridge.map_version()
        with self.lock:
            if ver != self.version:
                m = bridge.get_map()
                self.msg = sse_format('map', m) if m is not None else None
                self.version = ver
            return self.version, self.msg


map_cache = _MapCache()


def broadcaster():
    period = 1.0 / STATE_HZ
    scan_period = 1.0 / SCAN_MAX_HZ
    next_t = time.monotonic()
    last_scan_seq = -1
    last_scan_sent = 0.0
    last_map_ver = map_cache.get()[0]
    last_plan_ver = bridge.plan_version()
    last_plan_sent = 0.0
    while True:
        try:
            now = time.monotonic()
            if hub.client_count() > 0:
                hub.broadcast('state', state_payload())
                seq = bridge.scan_seq()
                if seq != last_scan_seq and now - last_scan_sent >= scan_period - 0.02:
                    sc = bridge.get_scan()
                    last_scan_seq = seq
                    if sc is not None:
                        hub.broadcast('scan', sc)
                        last_scan_sent = now
            ver, msg = map_cache.get()
            if ver != last_map_ver:
                last_map_ver = ver
                if msg is not None:
                    hub.broadcast_raw(msg)
            pver = bridge.plan_version()
            if pver != last_plan_ver and now - last_plan_sent >= PLAN_MIN_INTERVAL:
                last_plan_ver = pver
                last_plan_sent = now
                hub.broadcast('plan', bridge.get_plan())
        except Exception as e:  # noqa
            hub.log('error', 'server', u'broadcaster error: %s' % e)
            time.sleep(1.0)
        next_t += period
        delay = next_t - time.monotonic()
        if delay < -1.0:  # fell far behind; resync
            next_t = time.monotonic()
            delay = 0
        if delay > 0:
            time.sleep(delay)


# ============================================================================ Flask app
app = Flask(__name__, static_folder=STATIC_DIR, static_url_path='')
app.config['SEND_FILE_MAX_AGE_DEFAULT'] = 0
app.config['JSON_AS_ASCII'] = False
try:
    app.json.ensure_ascii = False  # Flask >= 2.3
except Exception:
    pass


class BadRequest(Exception):
    pass


def ok(message='', status=200, **extra):
    body = {'ok': True, 'message': message}
    body.update(extra)
    return jsonify(body), status


def fail(message, status, **extra):
    body = {'ok': False, 'message': message}
    body.update(extra)
    return jsonify(body), status


def _body():
    data = request.get_json(silent=True, force=True)
    if not isinstance(data, dict):
        raise BadRequest(u'請求內容必須是 JSON 物件')
    return data


def _num(d, key, limit=COORD_LIMIT):
    v = d.get(key)
    if isinstance(v, bool) or not isinstance(v, (int, float)):
        raise BadRequest(u'欄位 "%s" 必須是數字' % key)
    v = float(v)
    if not math.isfinite(v) or abs(v) > limit:
        raise BadRequest(u'欄位 "%s" 超出範圍' % key)
    return v


def _int(d, key):
    v = d.get(key)
    if isinstance(v, float) and math.isfinite(v) and v == int(v):
        v = int(v)
    if isinstance(v, bool) or not isinstance(v, int):
        raise BadRequest(u'欄位 "%s" 必須是整數' % key)
    return v


def _xyyaw(d):
    if not isinstance(d, dict):
        raise BadRequest(u'座標必須是 {x, y, yaw} 物件')
    return _num(d, 'x'), _num(d, 'y'), _num(d, 'yaw', 1000.0)


@app.errorhandler(BadRequest)
def _h_bad(e):
    return fail(str(e), 400)


@app.errorhandler(BridgeError)
def _h_bridge(e):
    return fail(e.message, e.status, **(getattr(e, 'extra', None) or {}))


@app.errorhandler(404)
def _h_404(e):
    return fail(u'找不到 %s' % request.path, 404)


@app.errorhandler(405)
def _h_405(e):
    return fail(u'不支援的方法 %s %s' % (request.method, request.path), 405)


@app.errorhandler(500)
def _h_500(e):
    return fail(u'伺服器錯誤: %s' % getattr(e, 'original_exception', e), 500)


@app.route('/')
def index():
    if not os.path.exists(os.path.join(STATIC_DIR, 'index.html')):
        return fail(u'static/index.html 不存在', 404)
    return send_from_directory(STATIC_DIR, 'index.html')


@app.route('/api/config', methods=['GET'])
def api_config():
    return jsonify(config_payload())


def _tune_sse_socket():
    """Give the SSE connection a send timeout so a dead client releases its thread (werkzeug
    catches socket.timeout / ConnectionError and closes the generator -> client removed)."""
    sock = request.environ.get('werkzeug.socket')
    if sock is None:
        return
    try:
        sock.settimeout(SSE_SEND_TIMEOUT)
    except Exception:
        pass
    try:
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_KEEPALIVE, 1)
        if hasattr(socket, 'TCP_USER_TIMEOUT'):
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_USER_TIMEOUT, SSE_TCP_USER_TIMEOUT_MS)
        if hasattr(socket, 'TCP_KEEPIDLE'):
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_KEEPIDLE, 10)
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_KEEPINTVL, 5)
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_KEEPCNT, 3)
    except Exception:
        pass


@app.route('/api/stream', methods=['GET'])
def api_stream():
    _tune_sse_socket()
    q = hub.add_client()

    def gen():
        try:
            yield 'retry: 2000\n\n'
            yield sse_format('config', config_payload())
            _, mmsg = map_cache.get()
            if mmsg is not None:
                yield mmsg
            yield sse_format('plan', bridge.get_plan())
            for entry in hub.recent_logs(LOG_ON_CONNECT):
                yield sse_format('log', entry)
            yield sse_format('state', state_payload())
            while True:
                try:
                    msg = q.get(timeout=PING_INTERVAL)
                except queue.Empty:
                    yield ': ping\n\n'
                    continue
                if msg is _CLOSE:
                    return
                yield msg
        finally:
            hub.remove_client(q)

    resp = Response(gen(), mimetype='text/event-stream')
    resp.headers['Cache-Control'] = 'no-cache'
    resp.headers['X-Accel-Buffering'] = 'no'
    resp.headers['Connection'] = 'keep-alive'
    return resp


@app.route('/api/maps', methods=['GET'])
def api_maps():
    return ok('', maps=maps.list_maps(), selected=maps.selected())


@app.route('/api/map/save', methods=['POST'])
def api_map_save():
    d = _body()
    if not pm.is_running('mapping'):
        return fail(u'請先啟動「建圖模式」再儲存地圖', 409)
    try:
        info = maps.save(d.get('name'), overwrite=bool(d.get('overwrite')), domain_id=DOMAIN_ID)
    except maps.MapError as e:
        return fail(e.message, e.status, **e.extra)
    hub.log('info', 'server', u'地圖已儲存：%s' % info['name'])
    return ok(u'地圖「%s」已儲存' % info['name'], map=info)


@app.route('/api/map/select', methods=['POST'])
def api_map_select():
    d = _body()
    try:
        name = maps.select(d.get('name'))
    except maps.MapError as e:
        return fail(e.message, e.status)
    msg = u'導航將使用地圖「%s」' % name
    if pm.is_running('nav'):
        msg += u'（導航模式正在執行，重新啟動導航模式後生效）'
    hub.log('info', 'server', msg)
    return ok(msg, selected=name)


@app.route('/api/process/<name>/start', methods=['POST'])
def api_proc_start(name):
    if name not in pm.profile_names():
        raise BadRequest(u'未知的模式 "%s"（可用: %s）' % (name, ', '.join(pm.profile_names())))
    success, msg = pm.request_start(name)
    if not success:
        return fail(msg, 503)
    # Both profiles run serial_port_node; some base boards only start streaming odometry
    # after their first command, so nudge them with zero Twists until /odom appears.
    bridge.wake_base()
    return ok(msg, procs=pm.status())


@app.route('/api/process/<name>/stop', methods=['POST'])
def api_proc_stop(name):
    if name not in pm.profile_names():
        raise BadRequest(u'未知的模式 "%s"（可用: %s）' % (name, ', '.join(pm.profile_names())))
    success, msg = pm.request_stop(name)
    if not success:
        return fail(msg, 503)
    return ok(msg, procs=pm.status())


@app.route('/api/initial_pose', methods=['POST'])
def api_initial_pose():
    x, y, yaw = _xyyaw(_body())
    return ok(bridge.set_initial_pose(x, y, yaw))


@app.route('/api/goal', methods=['POST'])
def api_goal():
    epoch = bridge.estop_epoch()  # captured on arrival: an E-STOP after this drops the goal
    x, y, yaw = _xyyaw(_body())
    return ok(bridge.send_goal(x, y, yaw, epoch=epoch))


@app.route('/api/waypoints', methods=['POST'])
def api_waypoints():
    epoch = bridge.estop_epoch()
    pts = _body().get('points')
    if not isinstance(pts, list) or not pts:
        raise BadRequest(u'"points" 必須是非空陣列')
    if len(pts) > MAX_WAYPOINTS:
        raise BadRequest(u'路徑點最多 %d 個' % MAX_WAYPOINTS)
    return ok(bridge.send_waypoints([_xyyaw(p) for p in pts], epoch=epoch))


@app.route('/api/cancel', methods=['POST'])
def api_cancel():
    return ok(bridge.cancel())


@app.route('/api/settings', methods=['GET'])
def api_settings_get():
    return ok('', settings=settings.all(), schema=settings.schema())


@app.route('/api/settings', methods=['POST'])
def api_settings_set():
    d = _body()
    try:
        values = settings.update(d.get('settings'))
    except ConfigError as e:
        raise BadRequest(str(e))
    hub.log('info', 'server', u'設定已更新：%s' % ', '.join('%s=%s' % kv for kv in sorted(d['settings'].items())))
    hub.broadcast('config', config_payload())     # every open panel picks up the new limits
    return ok(u'設定已儲存', settings=values)


@app.route('/api/hw/rescan', methods=['POST'])
def api_hw_rescan():
    hw.rescan()
    return ok(u'重新辨識序列埠裝置…')


@app.route('/api/cmd_vel', methods=['POST'])
def api_cmd_vel():
    d = _body()
    v = _num(d, 'v', 100.0)
    w = _num(d, 'w', 100.0)
    seq = _int(d, 'seq')
    epoch = _int(d, 'epoch')
    client_id = d.get('client_id')
    if not isinstance(client_id, str) or not client_id or len(client_id) > CLIENT_ID_MAX_LEN:
        raise BadRequest(u'欄位 "client_id" 必須是非空字串')
    res = bridge.cmd_vel(v, w, seq, client_id, epoch)
    return ok('', **res)


@app.route('/api/stop', methods=['POST'])
def api_stop():
    # Zero Twist first, no readiness check; ok:true whenever the zero was published.
    res = bridge.estop()
    if res['ok']:
        return ok(res['message'], estop_epoch=res['estop_epoch'])
    return fail(res['message'], 503, estop_epoch=res['estop_epoch'])


# ============================================================================ main
_shutting_down = threading.Event()


def _shutdown(signum, frame):
    if _shutting_down.is_set():
        os._exit(1)
    _shutting_down.set()
    hub.log('info', 'server', u'收到訊號 %d，關閉中：停止所有子程序' % signum)
    try:
        pm.shutdown()  # takes the op lock; E-STOP routine before signalling nav
    except Exception as e:  # noqa
        sys.stderr.write('pm.shutdown failed: %s\n' % e)
    try:
        bridge.shutdown()
    except Exception:
        pass
    sys.stdout.flush()
    os._exit(0)


class _DroppedClientFilter(logging.Filter):
    """Hide werkzeug's 'Error on request' traceback when an SSE client was dropped by the
    send timeout / TCP_USER_TIMEOUT (ETIMEDOUT) or simply went away; that is expected."""
    _EXPECTED = ('TimeoutError', 'ConnectionResetError', 'BrokenPipeError',
                 'ConnectionAbortedError', 'socket.timeout')

    def filter(self, record):
        try:
            msg = record.getMessage()
        except Exception:
            return True
        if not msg.startswith('Error on request'):
            return True
        last = msg.rstrip().splitlines()[-1] if msg.strip() else ''
        return last.split(':', 1)[0].strip() not in self._EXPECTED


AUTOSTART_DELAY_S = 4.0   # let hw_monitor identify the serial devices first


def _autostart():
    mode = settings.get('autostart_mode')
    if mode == 'none' or mode not in pm.profile_names():
        return
    time.sleep(AUTOSTART_DELAY_S)
    if any(p.get('running') for p in pm.status().values()):
        return
    hub.log('info', 'server', u'開機自動啟動：%s' % pm.profile_info()[mode]['label'])
    pm.request_start(mode)


def main():
    logging.getLogger('werkzeug').setLevel(logging.WARNING)
    logging.getLogger('werkzeug').addFilter(_DroppedClientFilter())
    signal.signal(signal.SIGINT, _shutdown)
    signal.signal(signal.SIGTERM, _shutdown)
    hub.log('info', 'server', u'AGV web server 啟動中 (port %d, ROS_DOMAIN_ID=%d)' % (PORT, DOMAIN_ID))
    pm.cleanup_orphans()
    bridge.start()
    hw.start()
    sysmon.start()
    safety.start()
    threading.Thread(target=_autostart, name='autostart', daemon=True).start()
    threading.Thread(target=broadcaster, name='broadcaster', daemon=True).start()
    threading.Thread(target=lidar_watchdog, name='lidar-watchdog', daemon=True).start()
    app.run(host=HOST, port=PORT, threaded=True, debug=False, use_reloader=False)


if __name__ == '__main__':
    main()
