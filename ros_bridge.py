"""rclpy bridge for the AGV web server (ROS 2 Humble, Python 3.10).

One node, spun by a MultiThreadedExecutor in a background thread. All getters return plain
dicts (JSON-ready) and are thread-safe. Commands raise BridgeError(status, message) on failure.

Everything tolerates nav / lidar not running yet: subscriptions, action clients, TF and the
latched /map are picked up whenever their publishers / servers appear.
"""
import base64
import collections
import concurrent.futures
import math
import threading
import time

import numpy as np

try:
    import rclpy
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.callback_groups import ReentrantCallbackGroup, MutuallyExclusiveCallbackGroup
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
    from rclpy.action import ActionClient
    from rclpy.time import Time
    from action_msgs.msg import GoalStatus
    from action_msgs.srv import CancelGoal
    from geometry_msgs.msg import Twist, PoseWithCovarianceStamped, PoseStamped
    from nav_msgs.msg import OccupancyGrid, Odometry, Path
    from sensor_msgs.msg import LaserScan
    from nav2_msgs.action import NavigateToPose, FollowWaypoints
    from std_srvs.srv import Trigger
    import tf2_ros
    _IMPORT_ERROR = None
except Exception as _e:  # noqa
    _IMPORT_ERROR = _e

# ----------------------------------------------------------------------------- constants
MANUAL_V_MAX = 0.5          # m/s default; the live limit is RosBridge.manual_v_max (settings)
MANUAL_W_MAX = 3.0          # rad/s; only a sanity cap: the steering angle is clamped by agv_base
MANUAL_TIMEOUT = 0.3        # deadman: last request must be younger than this
MANUAL_RATE_HZ = 10.0
MANUAL_MAX_CLIENTS = 64     # remembered client_id -> last applied seq entries
ESTOP_ZERO_COUNT = 5        # zero Twists published by the E-STOP routine ...
ESTOP_ZERO_PERIOD = 0.1     # ... one every 0.1 s (5 over 0.5 s)
TF_STALE_S = 1.5            # dynamic TF older than this -> pose is null
INITIAL_POSE_COV_XY = 0.25
INITIAL_POSE_COV_YAW = 0.068
RATE_WINDOW = 2.0
ODOM_TIMEOUT = 2.0
SCAN_MAX_POINTS = 720
PLAN_MAX_POINTS = 300
LIFECYCLE_POLL_S = 2.0

MAP_FRAME = 'map'
ODOM_FRAME = 'odom'
BASE_FRAME = 'base_link'
LASER_FRAME = 'laser'


class BridgeError(Exception):
    def __init__(self, status, message, **extra):
        Exception.__init__(self, message)
        self.status = status
        self.message = message
        self.extra = extra


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def _r(v, nd=3):
    try:
        v = float(v)
    except (TypeError, ValueError):
        return None
    if not math.isfinite(v):
        return None
    return round(v, nd)


def _pose_dict(x, y, yaw, frame=None):
    d = {'x': _r(x), 'y': _r(y), 'yaw': _r(yaw, 4)}
    if frame is not None:
        d['frame'] = frame
    return d


class _Rate(object):
    """Message rate over the last RATE_WINDOW seconds."""

    def __init__(self):
        self._t = collections.deque()
        self._lock = threading.Lock()

    def tick(self):
        now = time.monotonic()
        with self._lock:
            self._t.append(now)
            self._prune(now)

    def _prune(self, now):
        while self._t and now - self._t[0] > RATE_WINDOW:
            self._t.popleft()

    def hz(self):
        now = time.monotonic()
        with self._lock:
            self._prune(now)
            return round(len(self._t) / RATE_WINDOW, 2)


class RosBridge(object):
    def __init__(self, log_fn, domain_id=1):
        self._log = log_fn
        self._domain_id = domain_id
        self._lock = threading.RLock()
        self._ok = False
        self._node = None
        self._executor = None
        self._thread = None
        self._stopping = False

        # sensor state
        self._scan_msg = None
        self._scan_seq = 0
        self._scan_cache = (None, None)  # (seq, payload)
        self._scan_rate = _Rate()
        self._odom = None        # (mono_time, x, y, yaw, v, w)
        self.manual_v_max = MANUAL_V_MAX   # live manual speed limit (settings, see server.py)
        # last /cmd_vel seen from anyone + trip counters from /odom (guarded by _lock)
        self._motion = {'cmd_t': None, 'cmd_v': 0.0, 'cmd_w': 0.0, 'cmd_nonzero_t': None,
                        'trip_m': 0.0, 'moving_s': 0.0}
        self._odom_rate = _Rate()
        self._amcl = None        # (x, y, yaw)
        self._map_payload = None
        self._map_version = 0
        self._plan_payload = {'frame': MAP_FRAME, 'points': []}
        self._plan_version = 0
        self._plan_ignore_until = 0.0

        # lifecycle
        self._lc_active = {'nav2': False, 'localization': False}
        self._lc_pending = {}

        # navigation
        self._goal_gen = 0
        self._goal_handle = None
        self._nav = self._idle_nav()
        self._waypoints = None
        self._goal_sent_at = 0.0
        self._server_missing_since = None

        # manual drive + E-STOP latch. _drive_lock guards everything below *and* every /cmd_vel
        # publish, so epoch/seq checks, the state update and the publish are one atomic step.
        self._drive_lock = threading.RLock()
        self._cmd_pub = None
        self._estop_epoch = 0
        self._manual = {'active': False, 'v': 0.0, 'w': 0.0}
        self._manual_last_req = 0.0
        self._manual_last_pub = 0.0
        self._manual_seq = collections.OrderedDict()  # client_id -> last applied seq
        self._takeover_cancelled = False  # one cancel-all per manual takeover

        # executor dispatch queue (runs callables inside the command callback group)
        self._calls = collections.deque()
        self._gc = None

    # ------------------------------------------------------------------ lifecycle
    def start(self):
        if _IMPORT_ERROR is not None:
            self._log('error', 'ros', u'無法載入 ROS 2 Python 套件: %s' % _IMPORT_ERROR)
            return False
        try:
            rclpy.init(args=None)
            node = rclpy.create_node('agv_web')
            self._node = node
            self._setup(node)
            self._executor = MultiThreadedExecutor(num_threads=4)
            self._executor.add_node(node)
        except Exception as e:  # noqa
            self._log('error', 'ros', u'rclpy 初始化失敗: %s' % e)
            return False
        self._ok = True
        self._thread = threading.Thread(target=self._spin, name='ros-spin', daemon=True)
        self._thread.start()
        self._log('info', 'ros', u'ROS 節點 /agv_web 已啟動 (ROS_DOMAIN_ID=%s)' % self._domain_id)
        return True

    def _spin(self):
        try:
            self._executor.spin()
        except Exception as e:  # noqa
            if not self._stopping:
                self._log('error', 'ros', u'ROS executor 停止: %s' % e)
        finally:
            if not self._stopping:
                self._ok = False
            # the deadman timer no longer runs: never leave the last manual command latched
            self._manual_off_zero()

    def _manual_off_zero(self):
        """Deactivate manual drive; publish one zero Twist if it was active (best-effort)."""
        try:
            with self._drive_lock:
                was_manual = self._manual['active']
                self._manual = {'active': False, 'v': 0.0, 'w': 0.0}
                if was_manual:
                    self._publish_twist(0.0, 0.0)
        except Exception:
            pass

    def shutdown(self):
        if not self._ok:
            return
        self._manual_off_zero()
        self._stopping = True
        self._ok = False
        try:
            self._executor.shutdown(timeout_sec=1.0)
        except Exception:
            pass
        try:
            self._node.destroy_node()
        except Exception:
            pass
        try:
            rclpy.shutdown()
        except Exception:
            pass

    def ok(self):
        try:
            return bool(self._ok and self._thread is not None and self._thread.is_alive() and rclpy.ok())
        except Exception:
            return False

    # ------------------------------------------------------------------ setup
    def _setup(self, node):
        self._sensor_group = ReentrantCallbackGroup()
        self._cmd_group = MutuallyExclusiveCallbackGroup()
        self._svc_group = MutuallyExclusiveCallbackGroup()
        self._timer_group = MutuallyExclusiveCallbackGroup()

        # Best-effort subscriptions match both reliable and best-effort publishers.
        sensor_qos = QoSProfile(depth=2, history=HistoryPolicy.KEEP_LAST,
                                reliability=ReliabilityPolicy.BEST_EFFORT,
                                durability=DurabilityPolicy.VOLATILE)
        latched_qos = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                                 reliability=ReliabilityPolicy.RELIABLE,
                                 durability=DurabilityPolicy.TRANSIENT_LOCAL)
        plan_qos = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                              reliability=ReliabilityPolicy.BEST_EFFORT,
                              durability=DurabilityPolicy.VOLATILE)

        g = self._sensor_group
        node.create_subscription(LaserScan, '/scan', self._on_scan, sensor_qos, callback_group=g)
        node.create_subscription(Odometry, '/odom', self._on_odom, sensor_qos, callback_group=g)
        # every /cmd_vel (manual, Nav2, anyone): for the base-board sanity checks (safety.py)
        node.create_subscription(Twist, '/cmd_vel', self._on_cmd_seen, 10, callback_group=g)
        node.create_subscription(OccupancyGrid, '/map', self._on_map, latched_qos, callback_group=g)
        node.create_subscription(Path, '/plan', self._on_plan, plan_qos, callback_group=g)
        node.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self._on_amcl,
                                 latched_qos, callback_group=g)

        self._cmd_pub = node.create_publisher(Twist, '/cmd_vel', 10)
        self._initpose_pub = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)

        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, node)

        self._nav_client = ActionClient(node, NavigateToPose, '/navigate_to_pose',
                                        callback_group=self._cmd_group)
        self._wp_client = ActionClient(node, FollowWaypoints, '/follow_waypoints',
                                       callback_group=self._cmd_group)
        # Raw cancel services: an empty CancelGoal request cancels *all* goals on that server.
        self._cancel_clients = [
            node.create_client(CancelGoal, '/follow_waypoints/_action/cancel_goal',
                               callback_group=self._svc_group),
            node.create_client(CancelGoal, '/navigate_to_pose/_action/cancel_goal',
                               callback_group=self._svc_group),
        ]
        self._lc_clients = {
            'nav2': node.create_client(Trigger, '/lifecycle_manager_navigation/is_active',
                                       callback_group=self._svc_group),
            'localization': node.create_client(Trigger, '/lifecycle_manager_localization/is_active',
                                               callback_group=self._svc_group),
        }

        # armed only while manual drive is active (see cmd_vel / _on_manual_timer)
        self._manual_timer = node.create_timer(1.0 / MANUAL_RATE_HZ, self._on_manual_timer,
                                               callback_group=self._timer_group)
        node.create_timer(LIFECYCLE_POLL_S, self._on_lifecycle_timer, callback_group=self._svc_group)
        node.create_timer(1.0, self._on_nav_watchdog, callback_group=self._cmd_group)

        try:
            self._gc = node.create_guard_condition(self._on_dispatch, callback_group=self._cmd_group)
        except Exception as e:  # noqa
            self._gc = None
            self._log('warn', 'ros', u'guard condition 無法建立，改為直接呼叫: %s' % e)

    # ------------------------------------------------------------------ dispatch
    def _run_in_ros(self, fn, timeout=3.0):
        """Run fn inside the executor's command callback group (serialised with action client
        response handling, avoiding rclpy's send_goal_async race).
        On timeout the queued call is cancelled so it can never run later."""
        if self._gc is None:
            return fn()
        fut = concurrent.futures.Future()
        self._calls.append((fn, fut))
        self._gc.trigger()
        try:
            return fut.result(timeout=timeout)
        except concurrent.futures.TimeoutError:
            pass
        if fut.cancel():  # still queued: _on_dispatch will skip it
            raise BridgeError(503, u'ROS executor 無回應（指令已取消）')
        # already running inside the executor: it finishes quickly, report its real outcome
        try:
            return fut.result(timeout=2.0)
        except concurrent.futures.TimeoutError:
            raise BridgeError(503, u'ROS executor 無回應（指令狀態未知）')

    def _on_dispatch(self):
        while self._calls:
            try:
                fn, fut = self._calls.popleft()
            except IndexError:
                break
            if not fut.set_running_or_notify_cancel():
                continue
            try:
                fut.set_result(fn())
            except BaseException as e:  # noqa
                fut.set_exception(e)

    def _require_ros(self):
        if not self.ok():
            raise BridgeError(503, u'ROS 尚未就緒')

    # ------------------------------------------------------------------ callbacks
    def _on_scan(self, msg):
        self._scan_rate.tick()
        with self._lock:
            self._scan_msg = msg
            self._scan_seq += 1

    def _on_odom(self, msg):
        self._odom_rate.tick()
        p = msg.pose.pose
        t = msg.twist.twist
        now = time.monotonic()
        with self._lock:
            prev = self._odom
            self._odom = (now, p.position.x, p.position.y, yaw_from_quat(p.orientation),
                          t.linear.x, t.angular.z)
            if prev is not None:
                dt = now - prev[0]
                if 0 < dt < 0.5:
                    v = abs(t.linear.x)
                    self._motion['trip_m'] += v * dt
                    if v > 0.02:
                        self._motion['moving_s'] += dt

    def _on_cmd_seen(self, msg):
        v, w = msg.linear.x, msg.angular.z
        now = time.monotonic()
        with self._lock:
            m = self._motion
            m['cmd_t'], m['cmd_v'], m['cmd_w'] = now, v, w
            if abs(v) > 1e-3 or abs(w) > 1e-3:
                m['cmd_nonzero_t'] = now

    def motion(self):
        """Latest command / odometry samples and trip counters (for safety.py and the dashboard).
        Ages are seconds since the last message (None = never)."""
        now = time.monotonic()
        with self._lock:
            m = dict(self._motion)
            odom = self._odom
        age = lambda t: None if t is None else round(now - t, 3)
        return {
            'cmd_v': m['cmd_v'], 'cmd_w': m['cmd_w'], 'cmd_age': age(m['cmd_t']),
            'cmd_nonzero_age': age(m['cmd_nonzero_t']),
            'odom_v': odom[4] if odom else None, 'odom_age': age(odom[0]) if odom else None,
            'trip_m': m['trip_m'], 'moving_s': m['moving_s'],
        }

    def _on_amcl(self, msg):
        p = msg.pose.pose
        with self._lock:
            self._amcl = (p.position.x, p.position.y, yaw_from_quat(p.orientation))

    def nav_stopped(self):
        """Called when the nav launch has exited: forget everything it produced."""
        with self._lock:
            self._amcl = None
            busy = self._nav['status'] in ('sending', 'active')
            if busy:
                self._goal_gen += 1
                self._goal_handle = None
                self._nav['status'] = 'aborted'
        self._set_lc('nav2', False)
        self._set_lc('localization', False)
        self._clear_plan()
        if busy:
            self._log('warn', 'ros', u'導航模式已結束，進行中的目標視為中止')

    def _on_map(self, msg):
        try:
            info = msg.info
            raw = np.frombuffer(msg.data, dtype=np.int8) if not isinstance(msg.data, (list, tuple)) \
                else np.array(msg.data, dtype=np.int8)
            data = raw.astype(np.uint8)  # -1 -> 255, 0..100 unchanged
            payload = {
                'width': int(info.width),
                'height': int(info.height),
                'resolution': _r(info.resolution, 6),
                'origin': _pose_dict(info.origin.position.x, info.origin.position.y,
                                     yaw_from_quat(info.origin.orientation)),
                'frame': msg.header.frame_id or MAP_FRAME,
                'data_b64': base64.b64encode(data.tobytes()).decode('ascii'),
            }
        except Exception as e:  # noqa
            self._log('error', 'ros', u'地圖轉換失敗: %s' % e)
            return
        with self._lock:
            self._map_payload = payload
            self._map_version += 1
        self._log('info', 'ros', u'收到地圖 %dx%d @ %.3f m' % (payload['width'], payload['height'],
                                                             info.resolution))

    def _on_plan(self, msg):
        if time.monotonic() < self._plan_ignore_until:
            return
        poses = msg.poses
        n = len(poses)
        pts = []
        if n:
            step = max(1, int(math.ceil(n / float(PLAN_MAX_POINTS))))
            idx = list(range(0, n, step))
            if idx[-1] != n - 1:
                if len(idx) >= PLAN_MAX_POINTS:
                    idx[-1] = n - 1
                else:
                    idx.append(n - 1)
            for i in idx:
                pp = poses[i].pose.position
                pts.append([_r(pp.x), _r(pp.y)])
        self._set_plan(pts, msg.header.frame_id or MAP_FRAME)

    def _set_plan(self, pts, frame=MAP_FRAME):
        with self._lock:
            if not pts and not self._plan_payload['points']:
                return
            self._plan_payload = {'frame': frame, 'points': pts}
            self._plan_version += 1

    def _clear_plan(self):
        self._plan_ignore_until = time.monotonic() + 1.0
        self._set_plan([])

    # ------------------------------------------------------------------ timers
    def _on_manual_timer(self):
        with self._drive_lock:
            now = time.monotonic()
            if not self._manual['active']:
                self._manual_timer.cancel()  # idle: stop waking the executor at 10 Hz
                return
            age = now - self._manual_last_req
            if age < MANUAL_TIMEOUT:
                if now - self._manual_last_pub < 0.09:
                    return
                v, w = self._manual['v'], self._manual['w']
                self._manual_last_pub = now
                stale = False
            else:
                self._manual = {'active': False, 'v': 0.0, 'w': 0.0}
                self._takeover_cancelled = False
                v, w = 0.0, 0.0
                stale = True
            self._publish_twist(v, w)
        if stale:
            self._log('info', 'ros', u'手動控制結束（無新指令），已送出零速度')

    def _on_lifecycle_timer(self):
        now = time.monotonic()
        for key, cli in self._lc_clients.items():
            pend = self._lc_pending.get(key)
            if pend is not None:
                if now - pend < 2.0 * LIFECYCLE_POLL_S:
                    continue
                self._lc_pending.pop(key, None)
                self._set_lc(key, False)
            if not cli.service_is_ready():
                self._set_lc(key, False)
                continue
            self._lc_pending[key] = now
            fut = cli.call_async(Trigger.Request())
            fut.add_done_callback(lambda f, k=key: self._on_lc_result(k, f))

    def _on_lc_result(self, key, fut):
        self._lc_pending.pop(key, None)
        try:
            res = fut.result()
            active = bool(res.success)
        except Exception:
            active = False
        self._set_lc(key, active)

    def _set_lc(self, key, active):
        with self._lock:
            prev = self._lc_active.get(key)
            self._lc_active[key] = active
        if prev != active:
            name = 'Nav2' if key == 'nav2' else u'定位 (AMCL)'
            self._log('info', 'ros', u'%s %s' % (name, u'已啟用' if active else u'未啟用'))

    def _on_nav_watchdog(self):
        """If the action server disappears while a goal is active, mark it aborted."""
        with self._lock:
            status = self._nav['status']
            kind = self._nav['kind']
        if status not in ('sending', 'active'):
            self._server_missing_since = None
            return
        client = self._nav_client if kind == 'goal' else self._wp_client
        if client.server_is_ready():
            self._server_missing_since = None
            return
        now = time.monotonic()
        if self._server_missing_since is None:
            self._server_missing_since = now
            return
        if now - self._server_missing_since > 3.0:
            self._server_missing_since = None
            with self._lock:
                self._goal_gen += 1
                self._goal_handle = None
                self._nav['status'] = 'aborted'
            self._clear_plan()
            self._log('error', 'ros', u'導航 action server 消失，目標視為中止')

    # ------------------------------------------------------------------ getters
    def map_version(self):
        with self._lock:
            return self._map_version

    def get_map(self):
        with self._lock:
            return self._map_payload

    def plan_version(self):
        with self._lock:
            return self._plan_version

    def get_plan(self):
        with self._lock:
            return dict(self._plan_payload)

    def scan_seq(self):
        with self._lock:
            return self._scan_seq

    def get_scan(self):
        """Processed latest scan (≤ SCAN_MAX_POINTS points) or None."""
        with self._lock:
            msg = self._scan_msg
            seq = self._scan_seq
            cseq, cpay = self._scan_cache
        if msg is None:
            return None
        if cseq == seq:
            return cpay
        try:
            r = np.frombuffer(msg.ranges, dtype=np.float32) if not isinstance(msg.ranges, (list, tuple)) \
                else np.array(msg.ranges, dtype=np.float32)
            r = r.astype(np.float32, copy=True)
            n = r.size
            rmin = msg.range_min if msg.range_min > 0 else 0.0
            rmax = msg.range_max
            with np.errstate(invalid='ignore'):
                bad = ~np.isfinite(r) | (r < rmin) | (r > rmax)
            r[bad] = np.nan
            step = max(1, int(math.ceil(n / float(SCAN_MAX_POINTS)))) if n else 1
            if step > 1:
                pad = (-n) % step
                if pad:
                    r = np.concatenate([r, np.full(pad, np.nan, dtype=np.float32)])
                r = np.fmin.reduce(r.reshape(-1, step), axis=1)  # nearest return per bin
            vals = np.round(r.astype(np.float64), 3).tolist()
            ranges = [None if v != v else v for v in vals]
            payload = {
                'stamp': _r(msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9, 3),
                'frame': msg.header.frame_id or LASER_FRAME,
                'angle_min': _r(msg.angle_min, 6),
                'angle_increment': _r(msg.angle_increment * step, 6),
                'range_max': _r(rmax, 3),
                'ranges': ranges,
            }
        except Exception as e:  # noqa
            self._log('error', 'ros', u'雷射資料處理失敗: %s' % e)
            return None
        frame = payload['frame']
        lp = self._lookup(MAP_FRAME, frame)
        lp_frame = MAP_FRAME if lp else None
        if lp is None:
            lp = self._lookup(ODOM_FRAME, frame)
            lp_frame = ODOM_FRAME if lp else None
        payload['laser_pose'] = lp
        payload['laser_pose_frame'] = lp_frame
        with self._lock:
            self._scan_cache = (seq, payload)
        return payload

    def _lookup(self, target, source):
        """Latest target<-source transform as a pose dict, or None if unavailable or stale.
        lookup_transform(Time()) returns the latest *common* time of the chain: 0 when every link
        is static (always valid), otherwise the stamp of the oldest dynamic link. The TF buffer keeps
        the last transform forever once its publisher stops, so compare that stamp with now."""
        if not self.ok():
            return None
        try:
            if not self._tf_buffer.can_transform(target, source, Time()):
                return None
            t = self._tf_buffer.lookup_transform(target, source, Time())
            st = t.header.stamp
            if st.sec != 0 or st.nanosec != 0:
                now_ns = self._node.get_clock().now().nanoseconds
                age = (now_ns - (st.sec * 1000000000 + st.nanosec)) * 1e-9
                if age > TF_STALE_S:
                    return None
        except Exception:
            return None
        tr = t.transform.translation
        return _pose_dict(tr.x, tr.y, yaw_from_quat(t.transform.rotation))

    def estop_epoch(self):
        return self._estop_epoch

    def state(self):
        now = time.monotonic()
        pose = self._lookup(MAP_FRAME, BASE_FRAME)
        if pose is not None:
            pose['frame'] = MAP_FRAME
        with self._lock:
            if pose is None and self._amcl is not None and self._lc_active['localization']:
                pose = _pose_dict(self._amcl[0], self._amcl[1], self._amcl[2], MAP_FRAME)
            odom = self._odom
            if odom is not None and now - odom[0] <= ODOM_TIMEOUT:
                odom_pose = _pose_dict(odom[1], odom[2], odom[3])
                vel = {'v': _r(odom[4]), 'w': _r(odom[5])}
            else:
                odom_pose = None
                vel = None
            nav = dict(self._nav)
            nav['nav2_active'] = self._lc_active['nav2']
            nav['localization_active'] = self._lc_active['localization']
            map_received = self._map_payload is not None
        with self._drive_lock:
            manual = {'active': self._manual['active'], 'v': _r(self._manual['v']),
                      'w': _r(self._manual['w'])}
            epoch = self._estop_epoch
        return {
            'estop_epoch': epoch,
            'ros_ok': self.ok(),
            'pose': pose,
            'odom_pose': odom_pose,
            'vel': vel,
            'nav': nav,
            'rates': {'scan_hz': self._scan_rate.hz(), 'odom_hz': self._odom_rate.hz(),
                      'map_received': map_received},
            'manual': manual,
        }

    # ------------------------------------------------------------------ helpers
    @staticmethod
    def _idle_nav():
        return {'status': 'idle', 'kind': None, 'goal': None, 'distance_remaining': None,
                'eta_s': None, 'recoveries': 0, 'waypoint_index': None, 'waypoint_total': None,
                'waypoints': None}

    def _pose_stamped(self, x, y, yaw):
        ps = PoseStamped()
        ps.header.frame_id = MAP_FRAME
        ps.header.stamp = self._node.get_clock().now().to_msg()
        ps.pose.position.x = float(x)
        ps.pose.position.y = float(y)
        ps.pose.position.z = 0.0
        ps.pose.orientation.z = math.sin(yaw / 2.0)
        ps.pose.orientation.w = math.cos(yaw / 2.0)
        return ps

    def _publish_twist(self, v, w):
        """Publish on /cmd_vel. Callers hold _drive_lock (keeps publishes ordered with the
        manual-drive state). Returns True if the message was handed to rcl."""
        try:
            if self._cmd_pub is None:
                raise RuntimeError(u'publisher 尚未建立')
            t = Twist()
            t.linear.x = float(v)
            t.angular.z = float(w)
            self._cmd_pub.publish(t)
            return True
        except Exception as e:  # noqa
            self._log('error', 'ros', u'/cmd_vel 發布失敗: %s' % e)
            return False

    def _nav_busy(self):
        with self._lock:
            return self._nav['status'] in ('sending', 'active')

    # ------------------------------------------------------------------ commands
    def set_initial_pose(self, x, y, yaw):
        self._require_ros()
        if self._initpose_pub.get_subscription_count() == 0:
            raise BridgeError(503, u'沒有節點訂閱 /initialpose（AMCL 未啟動？請先啟動導航模式）')
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = MAP_FRAME
        msg.header.stamp = self._node.get_clock().now().to_msg()
        msg.pose.pose.position.x = float(x)
        msg.pose.pose.position.y = float(y)
        msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(yaw / 2.0)
        cov = [0.0] * 36
        cov[0] = INITIAL_POSE_COV_XY
        cov[7] = INITIAL_POSE_COV_XY
        cov[35] = INITIAL_POSE_COV_YAW
        msg.pose.covariance = cov
        self._initpose_pub.publish(msg)
        self._log('info', 'ros', u'設定初始位置 x=%.2f y=%.2f yaw=%.1f°' % (x, y, math.degrees(yaw)))
        return u'已設定初始位置'

    def _require_nav2_active(self):
        """Nav2 servers exist after 'configure' but reject goals until 'activate'."""
        with self._lock:
            active = self._lc_active['nav2']
        if not active and self._lc_clients['nav2'].service_is_ready():
            raise BridgeError(503, u'Nav2 尚未啟用（lifecycle 未 active，可能缺少 odom→base_link TF / 底盤未上電）')

    def _check_epoch(self, epoch):
        if epoch != self._estop_epoch:
            raise BridgeError(409, u'已緊急停止，目標未送出', estop_epoch=self._estop_epoch)

    def send_goal(self, x, y, yaw, epoch=None):
        """epoch: estop_epoch captured when the HTTP request arrived (None = now)."""
        if epoch is None:
            epoch = self._estop_epoch
        self._require_ros()
        self._check_epoch(epoch)
        if not self._nav_client.server_is_ready():
            raise BridgeError(503, u'導航 action server /navigate_to_pose 未就緒（導航模式是否已啟動？）')
        self._require_nav2_active()
        goal = NavigateToPose.Goal()
        goal.pose = self._pose_stamped(x, y, yaw)
        target = _pose_dict(x, y, yaw)
        self._run_in_ros(lambda: self._dispatch_goal('goal', self._nav_client, goal, target, None,
                                                     epoch))
        self._log('info', 'ros', u'送出導航目標 x=%.2f y=%.2f yaw=%.1f°' % (x, y, math.degrees(yaw)))
        return u'已送出導航目標'

    def send_waypoints(self, points, epoch=None):
        if epoch is None:
            epoch = self._estop_epoch
        self._require_ros()
        self._check_epoch(epoch)
        if not self._wp_client.server_is_ready():
            raise BridgeError(503, u'路徑點 action server /follow_waypoints 未就緒（導航模式是否已啟動？）')
        self._require_nav2_active()
        goal = FollowWaypoints.Goal()
        goal.poses = [self._pose_stamped(p[0], p[1], p[2]) for p in points]
        wps = [_pose_dict(*p) for p in points]
        self._run_in_ros(lambda: self._dispatch_goal('waypoints', self._wp_client, goal, wps[0], wps,
                                                     epoch))
        self._log('info', 'ros', u'送出 %d 個路徑點' % len(points))
        return u'已送出 %d 個路徑點' % len(points)

    def _dispatch_goal(self, kind, client, goal, target, waypoints, epoch):
        # runs inside the executor (cmd group)
        with self._lock:
            # E-STOP since the request arrived? drop it. Checked under _lock together with the
            # 'sending' transition: estop() bumps the epoch *before* _cancel_all() inspects the
            # status, so either we see the new epoch here or _cancel_all sees 'sending'.
            self._check_epoch(epoch)
            self._goal_gen += 1
            gen = self._goal_gen
            old = self._goal_handle
            self._goal_handle = None
            self._nav = self._idle_nav()
            self._nav.update({'status': 'sending', 'kind': kind, 'goal': target})
            if waypoints:
                self._nav.update({'waypoint_index': 0, 'waypoint_total': len(waypoints),
                                  'waypoints': waypoints})
            self._waypoints = waypoints
            self._goal_sent_at = time.monotonic()
        with self._drive_lock:
            self._takeover_cancelled = False  # a new goal: the next manual takeover cancels it
        if old is not None:
            try:
                old.cancel_goal_async()
            except Exception:
                pass
        fut = client.send_goal_async(goal, feedback_callback=lambda fb: self._on_feedback(gen, kind, fb))
        fut.add_done_callback(lambda f: self._on_goal_response(gen, kind, f))

    def _on_goal_response(self, gen, kind, fut):
        try:
            gh = fut.result()
        except Exception as e:  # noqa
            with self._lock:
                if gen == self._goal_gen:
                    self._nav['status'] = 'aborted'
            self._log('error', 'ros', u'送出目標失敗: %s' % e)
            return
        with self._lock:
            current = gen == self._goal_gen
            if current and gh.accepted:
                self._goal_handle = gh
                self._nav['status'] = 'active'
            elif current:
                self._nav['status'] = 'rejected'
        if not current:
            if gh.accepted:
                gh.cancel_goal_async()
            return
        if not gh.accepted:
            self._log('warn', 'ros', u'導航目標被拒絕')
            self._clear_plan()
            return
        self._log('info', 'ros', u'導航目標已接受')
        rf = gh.get_result_async()
        rf.add_done_callback(lambda f: self._on_result(gen, kind, f))

    def _on_feedback(self, gen, kind, fb_msg):
        fb = fb_msg.feedback
        with self._lock:
            if gen != self._goal_gen or self._nav['status'] not in ('active', 'sending'):
                return
            if kind == 'goal':
                dist = _r(getattr(fb, 'distance_remaining', None))
                self._nav['distance_remaining'] = dist
                eta = getattr(fb, 'estimated_time_remaining', None)
                eta_s = _r(eta.sec + eta.nanosec * 1e-9, 1) if eta is not None else None
                # Nav2 reports 0 when the robot is not moving (speed unknown) -> null
                if eta_s is not None and eta_s <= 0.0 and dist is not None and dist > 0.05:
                    eta_s = None
                self._nav['eta_s'] = eta_s
                self._nav['recoveries'] = int(getattr(fb, 'number_of_recoveries', 0) or 0)
            else:
                idx = int(getattr(fb, 'current_waypoint', 0))
                self._nav['waypoint_index'] = idx
                if self._waypoints and 0 <= idx < len(self._waypoints):
                    self._nav['goal'] = self._waypoints[idx]

    def _on_result(self, gen, kind, fut):
        try:
            res = fut.result()
            code = res.status
        except Exception as e:  # noqa
            code = None
            res = None
            self._log('error', 'ros', u'取得導航結果失敗: %s' % e)
        status = {GoalStatus.STATUS_SUCCEEDED: 'succeeded',
                  GoalStatus.STATUS_CANCELED: 'canceled',
                  GoalStatus.STATUS_ABORTED: 'aborted'}.get(code, 'aborted')
        with self._lock:
            if gen != self._goal_gen:
                return
            self._nav['status'] = status
            self._goal_handle = None
            if status == 'succeeded':
                self._nav['distance_remaining'] = 0.0
                self._nav['eta_s'] = 0.0
        self._clear_plan()
        extra = ''
        if kind == 'waypoints' and res is not None:
            missed = list(getattr(res.result, 'missed_waypoints', []) or [])
            if missed:
                extra = u'（未到達路徑點: %s）' % ', '.join(str(i) for i in missed)
        level = 'info' if status in ('succeeded', 'canceled') else 'warn'
        label = {'succeeded': u'成功', 'canceled': u'已取消', 'aborted': u'中止'}[status]
        self._log(level, 'ros', u'導航結果: %s%s' % (label, extra))

    def _cancel_all(self):
        """Cancel every goal on both Nav2 action servers. Returns number of servers asked."""
        asked = 0
        for cli in self._cancel_clients:
            try:
                if cli.service_is_ready():
                    cli.call_async(CancelGoal.Request())  # zero id + zero stamp = cancel all
                    asked += 1
            except Exception as e:  # noqa
                self._log('warn', 'ros', u'取消目標失敗: %s' % e)
        with self._lock:
            if self._nav['status'] == 'sending':
                # response not back yet: invalidate; _on_goal_response will cancel it
                self._goal_gen += 1
                self._nav['status'] = 'canceled'
            elif self._nav['status'] == 'active' and asked == 0:
                self._goal_gen += 1
                self._goal_handle = None
                self._nav['status'] = 'canceled'
        if asked == 0:
            self._clear_plan()
        return asked

    def cancel(self):
        self._require_ros()
        busy = self._nav_busy()
        asked = self._cancel_all()
        if asked == 0 and not busy:
            return u'沒有進行中的導航目標'
        if asked == 0:
            raise BridgeError(503, u'導航 action server 未就緒，無法取消')
        self._log('info', 'ros', u'已要求取消導航')
        return u'已要求取消導航'

    def cmd_vel(self, v, w, seq, client_id, epoch):
        """Manual drive. seq: strictly increasing per client_id; epoch must equal estop_epoch.
        Epoch check, seq check, state update and the publish are one step under _drive_lock, so a
        late / out-of-order request can never be published after a newer one or after an E-STOP."""
        self._require_ros()
        vmax = self.manual_v_max
        v = max(-vmax, min(vmax, float(v)))
        w = max(-MANUAL_W_MAX, min(MANUAL_W_MAX, float(w)))
        nonzero = abs(v) > 1e-4 or abs(w) > 1e-4
        takeover = False
        with self._drive_lock:
            if epoch != self._estop_epoch:
                raise BridgeError(409, u'已緊急停止：放開後再操作', estop_epoch=self._estop_epoch)
            last = self._manual_seq.get(client_id)
            if last is not None and seq <= last:
                return {'ignored': True, 'active': self._manual['active'],
                        'v': _r(self._manual['v']), 'w': _r(self._manual['w'])}
            self._manual_seq[client_id] = seq
            self._manual_seq.move_to_end(client_id)
            while len(self._manual_seq) > MANUAL_MAX_CLIENTS:
                self._manual_seq.popitem(last=False)
            was_active = self._manual['active']
            if not was_active and not nonzero:
                return {'v': 0.0, 'w': 0.0, 'active': False}
            now = time.monotonic()
            self._manual = {'active': True, 'v': v, 'w': w}
            self._manual_last_req = now
            self._manual_last_pub = now
            if not was_active or self._manual_timer.is_canceled():
                self._manual_timer.reset()
                if self._gc is not None:
                    self._gc.trigger()  # wake the executor so it re-arms with the timer
            if nonzero and not self._takeover_cancelled:
                self._takeover_cancelled = True
                takeover = True
            self._publish_twist(v, w)
        if not was_active:
            self._log('info', 'ros', u'手動控制開始')
        if takeover and self._nav_busy():
            self._cancel_all()
            self._log('warn', 'ros', u'手動控制介入，已取消導航目標')
        return {'v': _r(v), 'w': _r(w), 'active': True}

    def wake_base(self, duration=40.0, period=2.0):
        """Some base boards stay silent until they receive their first command. After a profile
        that runs serial_port_node starts, publish a zero Twist every `period` s while no /odom
        has been seen (and nobody is driving / navigating), for up to `duration` s. Background."""
        def _run():
            t_end = time.monotonic() + duration
            sent = 0
            while time.monotonic() < t_end and not self._stop_evt_is_set():
                time.sleep(period)
                if self._odom_rate.hz() > 0:
                    if sent:
                        self._log('info', 'ros', u'底盤已回應（送出 %d 次零速度喚醒）' % sent)
                    return
                if self._nav_busy():
                    continue
                with self._drive_lock:
                    if self._manual['active']:
                        continue
                    if self._publish_twist(0.0, 0.0):
                        sent += 1
            if sent:
                self._log('warn', 'ros', u'底盤沒有回應里程計（已送出 %d 次零速度喚醒）'
                                         u' — 請檢查底盤電源與序列線' % sent)
        threading.Thread(target=_run, name='wake-base', daemon=True).start()

    def _stop_evt_is_set(self):
        ev = getattr(self, '_stop_evt', None)
        return ev is not None and ev.is_set()

    def estop(self, reason=None, wait=False):
        """E-STOP routine: bump estop_epoch, publish a zero Twist *first* (no readiness check),
        cancel all goals, then ESTOP_ZERO_COUNT zeros in total over 0.5 s (in the background
        unless wait=True). Returns {'ok', 'message', 'estop_epoch'}; ok = zero was published."""
        with self._drive_lock:
            self._estop_epoch += 1
            epoch = self._estop_epoch
            self._manual = {'active': False, 'v': 0.0, 'w': 0.0}
            self._takeover_cancelled = False
            published = self._publish_twist(0.0, 0.0)
        problems = []
        if not published:
            problems.append(u'零速度發布失敗')
        if not self.ok():
            problems.append(u'ROS 未就緒')
        if self._node is not None:
            try:
                self._cancel_all()
            except Exception as e:  # noqa
                problems.append(u'取消導航失敗: %s' % e)

        def _zeros():
            for _ in range(ESTOP_ZERO_COUNT - 1):
                time.sleep(ESTOP_ZERO_PERIOD)
                with self._drive_lock:
                    # a fresh manual command (new epoch) or a newer E-STOP owns /cmd_vel now
                    if self._manual['active'] or self._estop_epoch != epoch:
                        return
                    self._publish_twist(0.0, 0.0)

        if wait:
            _zeros()
        else:
            threading.Thread(target=_zeros, name='estop', daemon=True).start()
        msg = reason or u'緊急停止'
        if problems:
            msg = u'%s（%s）' % (msg, u'；'.join(problems))
        self._log('warn' if published else 'error', 'ros',
                  u'%s：已取消導航並送出零速度 (estop_epoch=%d)%s'
                  % (reason or u'緊急停止', epoch, (u' — ' + u'；'.join(problems)) if problems else u''))
        return {'ok': published, 'message': msg, 'estop_epoch': epoch}
