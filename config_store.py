"""User settings editable from the web panel, stored in config/agv_config.yaml.

Only keys listed in SCHEMA exist; values are validated against their range / choices. The file
is written atomically and holds every key, so it can also be edited by hand (read at start).

Schema fields: type (float | choice), default, min/max/step (float), choices (choice),
label, unit, group (settings-page section), apply ('now' = immediately, 'restart' = when the
mode is (re)started, 'boot' = next server start)."""
import os
import threading

import yaml

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
CONFIG_FILE = os.path.join(BASE_DIR, 'config', 'agv_config.yaml')

GROUPS = [
    ('drive', u'手動駕駛'),
    ('vehicle', u'車輛參數'),
    ('nav', u'導航'),
    ('system', u'系統'),
]

SCHEMA = {
    # ---- manual driving
    'manual_speed': dict(type='float', default=0.5, min=0.05, max=1.0, step=0.05, unit='m/s',
                         label=u'手動最高速度', group='drive', apply='now'),
    # ---- vehicle (base-board driver, applied when a mode starts)
    'steer_gain': dict(type='float', default=0.52, min=0.2, max=1.5, step=0.01, unit='',
                       label=u'轉向校正係數', group='vehicle', apply='restart',
                       help=u'前輪實際角度 ÷ 指令角度（2026-11-16 實測 0.52）'),
    'wheelbase': dict(type='float', default=0.15, min=0.05, max=0.6, step=0.005, unit='m',
                      label=u'軸距', group='vehicle', apply='restart',
                      help=u'前後輪軸中心距離'),
    'max_steer': dict(type='float', default=0.6, min=0.1, max=1.0, step=0.05, unit='rad',
                      label=u'轉向指令上限', group='vehicle', apply='restart',
                      help=u'送給下控板的最大轉向值（實際角度 = 此值 × 校正係數）'),
    # ---- navigation (written into the Nav2 params when nav mode starts)
    'nav_speed': dict(type='float', default=0.12, min=0.05, max=0.5, step=0.01, unit='m/s',
                      label=u'導航速度', group='nav', apply='restart'),
    'min_turn_radius': dict(type='float', default=0.55, min=0.2, max=2.0, step=0.05, unit='m',
                            label=u'最小轉彎半徑', group='nav', apply='restart',
                            help=u'路徑規劃用；實測約 0.47–0.5 m，略大一點比較好跟'),
    'initial_x': dict(type='float', default=3.1, min=-1000, max=1000, step=0.01, unit='m',
                      label=u'預設初始位置 X', group='nav', apply='restart'),
    'initial_y': dict(type='float', default=-0.24, min=-1000, max=1000, step=0.01, unit='m',
                      label=u'預設初始位置 Y', group='nav', apply='restart'),
    'initial_yaw': dict(type='float', default=-3.13, min=-3.1416, max=3.1416, step=0.01, unit='rad',
                        label=u'預設初始方向', group='nav', apply='restart'),
    # ---- system
    'autostart_mode': dict(type='choice', default='lidar', group='system', apply='boot',
                           choices=[('none', u'不啟動'), ('lidar', u'手動模式'),
                                    ('mapping', u'建圖模式'), ('nav', u'導航模式')],
                           label=u'開機自動啟動'),
}
# Speed presets (gears) shown next to the drive controls; selecting one sets manual_speed.
GEARS = [('slow', u'慢', 0.15), ('mid', u'中', 0.3), ('fast', u'快', 0.8)]   # fast 0.5 -> 0.8 (user: faster)


class ConfigError(Exception):
    pass


class ConfigStore(object):
    def __init__(self, log_fn):
        self._log = log_fn
        self._lock = threading.Lock()
        self._values = dict((k, s['default']) for k, s in SCHEMA.items())
        self._listeners = []
        self._load()

    def _load(self):
        if not os.path.exists(CONFIG_FILE):
            return
        try:
            with open(CONFIG_FILE) as f:
                data = yaml.safe_load(f) or {}
            for k, v in data.items():
                if k in SCHEMA:
                    try:
                        self._values[k] = self._check(k, v)
                    except ConfigError as e:
                        self._log('warn', 'server', u'設定檔 %s 的 %s 無效（%s），使用預設值' % (CONFIG_FILE, k, e))
        except Exception as e:  # noqa
            self._log('error', 'server', u'讀取設定檔失敗，使用預設值: %s' % e)

    @staticmethod
    def _check(key, value):
        s = SCHEMA[key]
        if s['type'] == 'choice':
            if value not in [c[0] for c in s['choices']]:
                raise ConfigError(u'必須是：' + u'、'.join(c[1] for c in s['choices']))
            return value
        if isinstance(value, bool):
            raise ConfigError(u'必須是數字')
        try:
            v = float(value)
        except (TypeError, ValueError):
            raise ConfigError(u'必須是數字')
        if v != v:
            raise ConfigError(u'必須是數字')
        if v < s['min'] or v > s['max']:
            raise ConfigError(u'範圍 %s – %s' % (s['min'], s['max']))
        return v

    def get(self, key):
        with self._lock:
            return self._values[key]

    def all(self):
        with self._lock:
            return dict(self._values)

    def schema(self):
        out = {}
        for k, s in SCHEMA.items():
            d = dict(s)
            if 'choices' in d:
                d['choices'] = [list(c) for c in d['choices']]
            out[k] = d
        return out

    @staticmethod
    def groups():
        return [list(g) for g in GROUPS]

    @staticmethod
    def gears():
        return [{'id': g[0], 'label': g[1], 'speed': g[2]} for g in GEARS]

    def on_change(self, fn):
        self._listeners.append(fn)

    def update(self, changes):
        """Validate all, then apply + save. Raises ConfigError(message) on the first bad key."""
        if not isinstance(changes, dict) or not changes:
            raise ConfigError(u'沒有要變更的設定')
        checked = {}
        for k, v in changes.items():
            if k not in SCHEMA:
                raise ConfigError(u'未知的設定：%s' % k)
            try:
                checked[k] = self._check(k, v)
            except ConfigError as e:
                raise ConfigError(u'%s：%s' % (SCHEMA[k]['label'], e))
        with self._lock:
            self._values.update(checked)
            values = dict(self._values)
        os.makedirs(os.path.dirname(CONFIG_FILE), exist_ok=True)
        tmp = CONFIG_FILE + '.tmp'
        with open(tmp, 'w') as f:
            f.write('# AGV 控制台設定（網頁「設定」分頁會改寫此檔）\n')
            yaml.safe_dump(values, f, allow_unicode=True, default_flow_style=False, sort_keys=True)
        os.replace(tmp, CONFIG_FILE)
        for fn in self._listeners:
            try:
                fn(values)
            except Exception as e:  # noqa
                self._log('error', 'server', u'套用設定失敗: %s' % e)
        return values
