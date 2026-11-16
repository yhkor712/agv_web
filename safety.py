"""Alerts, drive readiness and base-board sanity checks (runs at 5 Hz, with or without viewers).

alerts : list of {id, level: error|warn|info, title, detail, since} shown in the panel.
drive  : {ready, reason} - the panel disables the drive controls while not ready.
stats  : trip / total distance and driving time (total persisted in .agv_stats.json).

Base-board checks (the board once spun a wheel at full speed by itself after power-up):
  runaway : no non-zero /cmd_vel for RUNAWAY_QUIET_S but the wheels report > RUNAWAY_V for
            RUNAWAY_HOLD_S -> alert + automatic E-STOP (once per episode);
  stall   : a speed command for STALL_HOLD_S but the wheels do not turn -> warning.
"""
import json
import os
import threading
import time

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
STATS_FILE = os.path.join(BASE_DIR, '.agv_stats.json')
PERIOD = 0.2

RUNAWAY_V = 0.08          # m/s reported by the board
RUNAWAY_QUIET_S = 1.5     # no non-zero command for this long ...
RUNAWAY_HOLD_S = 1.0      # ... while moving for this long
STALL_CMD_V = 0.08
STALL_V = 0.02
STALL_HOLD_S = 2.0
BASE_SILENT_S = 3.0       # mode running, base device present, no /odom for this long
LIDAR_SILENT_S = 25.0     # (the server's lidar watchdog restarts the driver after 20 s)
STARTUP_GRACE_S = 6.0     # after a mode starts, give the drivers this long before complaining
TEMP_WARN, TEMP_ERR = 75.0, 80.0
DISK_WARN = 2 * 1024 ** 3
SAVE_EVERY_S = 30.0

MODE_LABEL = {'lidar': u'手動模式', 'mapping': u'建圖模式', 'nav': u'導航模式'}


class Safety(object):
    def __init__(self, bridge, pm, hw, sysmon, log_fn):
        self._bridge, self._pm, self._hw, self._sys, self._log = bridge, pm, hw, sysmon, log_fn
        self._lock = threading.Lock()
        self._cond = {}             # id -> monotonic time the condition became true
        self._since = {}            # id -> wall time (for display)
        self._runaway_fired = False
        self._snap = {'alerts': [], 'drive': {'ready': False, 'reason': u'啟動中…'}, 'stats': {}}
        self._total0 = self._load_stats()
        self._saved_total = None
        self._last_save = time.monotonic()

    def start(self):
        threading.Thread(target=self._loop, name='safety', daemon=True).start()

    def snapshot(self):
        with self._lock:
            return self._snap

    # ------------------------------------------------------------------ helpers
    def _held(self, cid, cond, hold_s, now):
        """True once cond has been true continuously for hold_s."""
        if not cond:
            self._cond.pop(cid, None)
            self._since.pop(cid, None)
            return False
        if cid not in self._cond:
            self._cond[cid] = now
            self._since[cid] = round(time.time(), 1)
        return now - self._cond[cid] >= hold_s

    def _alert(self, out, cid, level, title, detail=''):
        out.append({'id': cid, 'level': level, 'title': title, 'detail': detail,
                    'since': self._since.get(cid) or round(time.time(), 1)})

    @staticmethod
    def _load_stats():
        try:
            with open(STATS_FILE) as f:
                d = json.load(f)
            return {'total_m': float(d.get('total_m', 0)), 'total_moving_s': float(d.get('total_moving_s', 0))}
        except Exception:
            return {'total_m': 0.0, 'total_moving_s': 0.0}

    def _save_stats(self, stats, now):
        if now - self._last_save < SAVE_EVERY_S:
            return
        self._last_save = now
        key = (round(stats['total_m'], 1), round(stats['total_moving_s']))
        if key == self._saved_total:
            return
        try:
            tmp = STATS_FILE + '.tmp'
            with open(tmp, 'w') as f:
                json.dump({'total_m': stats['total_m'], 'total_moving_s': stats['total_moving_s']}, f)
            os.replace(tmp, STATS_FILE)
            self._saved_total = key
        except Exception:
            pass

    # ------------------------------------------------------------------ loop
    def _loop(self):
        while True:
            try:
                self._tick()
            except Exception as e:  # noqa
                self._log('error', 'server', u'安全監控錯誤: %s' % e)
                time.sleep(1.0)
            time.sleep(PERIOD)

    def _tick(self):
        now = time.monotonic()
        st = self._bridge.state()
        mo = self._bridge.motion()
        hw = self._hw.status()
        sysm = self._sys.snapshot()
        procs = self._pm.status()
        rates = st.get('rates') or {}
        running = [n for n, p in procs.items() if p.get('running')]
        mode = running[0] if running else None
        since = self._pm.running_since(mode) if mode else None
        up_s = time.time() - since if since else 0.0
        in_grace = mode is not None and up_s < STARTUP_GRACE_S
        roles = hw['roles']
        unknown = [d for d in hw['devices'] if d.get('state') == 'unknown']
        probing = [d for d in hw['devices'] if d.get('state') == 'probing']
        alerts = []

        # ---- ROS
        if not st.get('ros_ok'):
            self._alert(alerts, 'ros', 'error', u'ROS 未就緒', u'網頁服務的 ROS 節點沒有啟動')

        # ---- base board
        base_dev = roles['base']['dev']
        if base_dev is None:
            if unknown:
                detail = u'偵測到無法辨識的裝置 %s，可能是下控板未上電或 ESP32 未啟動（可按下控板的 Reset 或重新上電）' \
                         % '、'.join(d['path'] for d in unknown)
            elif probing:
                detail = u'正在辨識 %s…' % '、'.join(d['path'] for d in probing)
            else:
                detail = u'找不到下控板的 USB 裝置，請檢查 USB 線與下控板電源'
            self._alert(alerts, 'base_absent', 'error' if mode else 'warn', u'下控板未連接', detail)
        base_silent = self._held('base_silent', base_dev is not None and mode is not None and not in_grace
                                 and not rates.get('odom_hz'), BASE_SILENT_S, now)
        if base_silent:
            self._alert(alerts, 'base_silent', 'error', u'下控板沒有回傳資料',
                        u'%s 已連接但沒有資料：下控板可能未上電、ESP32 未啟動或 UART 線鬆脫' % base_dev)

        # runaway: wheels turning with no command
        odom_fresh = mo['odom_age'] is not None and mo['odom_age'] < 0.5
        quiet = mo['cmd_nonzero_age'] is None or mo['cmd_nonzero_age'] > RUNAWAY_QUIET_S
        runaway = self._held('runaway', odom_fresh and quiet and abs(mo['odom_v'] or 0) > RUNAWAY_V,
                             RUNAWAY_HOLD_S, now)
        if runaway:
            self._alert(alerts, 'runaway', 'error', u'下控板異常：沒有指令但車輪在轉',
                        u'已自動緊急停止。若車輪仍在轉，請立即關閉電源並檢查下控板（回報速度 %.2f m/s）'
                        % (mo['odom_v'] or 0))
            if not self._runaway_fired:
                self._runaway_fired = True
                self._log('error', 'server', u'下控板異常：沒有速度指令，車輪卻以 %.2f m/s 轉動 → 自動緊急停止'
                          % (mo['odom_v'] or 0))
                try:
                    self._bridge.estop(reason=u'下控板異常自動急停')
                except Exception as e:  # noqa
                    self._log('error', 'server', u'自動急停失敗: %s' % e)
        elif 'runaway' not in self._cond:
            self._runaway_fired = False

        # stall: commanded but not moving
        cmd_live = mo['cmd_age'] is not None and mo['cmd_age'] < 0.6
        stall = self._held('stall', odom_fresh and cmd_live and abs(mo['cmd_v']) >= STALL_CMD_V
                           and abs(mo['odom_v'] or 0) < STALL_V, STALL_HOLD_S, now)
        if stall:
            self._alert(alerts, 'stall', 'warn', u'有速度指令但車輪沒有轉',
                        u'可能是馬達電源沒開、車子被卡住，或下控板沒有執行指令')

        # ---- lidar
        lidar_dev = roles['lidar']['dev']
        if lidar_dev is None:
            self._alert(alerts, 'lidar_absent', 'warn', u'光達未連接',
                        u'手動駕駛仍可使用；建圖與導航需要光達')
        if self._held('lidar_silent', lidar_dev is not None and mode is not None and not in_grace
                      and not rates.get('scan_hz'), LIDAR_SILENT_S, now):
            self._alert(alerts, 'lidar_silent', 'warn', u'光達沒有資料', u'%s 已連接但沒有掃描資料' % lidar_dev)
        if unknown and base_dev is not None and lidar_dev is not None:
            self._alert(alerts, 'hw_unknown', 'info', u'多出無法辨識的序列埠裝置',
                        '、'.join(d['path'] for d in unknown))

        # ---- system
        pw = sysm.get('power') or {}
        if pw.get('undervolt_now'):
            self._alert(alerts, 'undervolt', 'error', u'樹莓派電壓不足',
                        u'電源供應不穩（降壓模組或電池電量），可能造成當機或 USB 斷線')
        elif pw.get('undervolt_since_boot'):
            self._alert(alerts, 'undervolt_boot', 'info', u'開機後曾發生電壓不足', u'請留意電池電量與降壓模組')
        t = sysm.get('cpu_temp')
        if t is not None and t >= TEMP_WARN:
            self._alert(alerts, 'temp', 'error' if t >= TEMP_ERR else 'warn', u'CPU 溫度過高',
                        u'%.1f °C，請檢查散熱' % t)
        if sysm.get('disk_free') is not None and sysm['disk_free'] < DISK_WARN:
            self._alert(alerts, 'disk', 'warn', u'磁碟空間不足',
                        u'剩餘 %.1f GB' % (sysm['disk_free'] / 1024.0 ** 3))

        # ---- drive readiness (the panel disables the drive controls otherwise)
        if not st.get('ros_ok'):
            reason = u'ROS 未就緒'
        elif mode is None:
            reason = u'尚未啟動模式（選單 → 模式）'
        elif base_dev is None:
            reason = u'下控板未連接'
        elif runaway:
            reason = u'下控板異常，已緊急停止'
        elif not rates.get('odom_hz'):
            reason = u'模式啟動中…' if in_grace else u'下控板沒有回應（未上電或未啟動？）'
        else:
            reason = ''
        drive = {'ready': not reason, 'reason': reason, 'mode': mode,
                 'mode_label': MODE_LABEL.get(mode, '')}

        # ---- stats
        stats = {
            'trip_m': round(mo['trip_m'], 2), 'trip_moving_s': round(mo['moving_s'], 1),
            'total_m': self._total0['total_m'] + mo['trip_m'],
            'total_moving_s': self._total0['total_moving_s'] + mo['moving_s'],
        }
        self._save_stats(stats, now)
        stats['total_m'] = round(stats['total_m'], 1)
        stats['total_moving_s'] = round(stats['total_moving_s'])

        order = {'error': 0, 'warn': 1, 'info': 2}
        alerts.sort(key=lambda a: order[a['level']])
        with self._lock:
            self._snap = {'alerts': alerts, 'drive': drive, 'stats': stats}
