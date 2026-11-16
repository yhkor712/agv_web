"""User settings editable from the web panel, stored in config/agv_config.yaml.

Only keys listed in SCHEMA exist; values are validated against their range. The file is
written atomically and holds every key, so it can also be edited by hand (read at start)."""
import os
import threading

import yaml

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
CONFIG_FILE = os.path.join(BASE_DIR, 'config', 'agv_config.yaml')

# numbers : key: (float, default, min, max, label, unit)
# choices : key: (str, default, [(value, label), ...], None, label, '')
SCHEMA = {
    'manual_speed': (float, 0.5, 0.05, 1.0, u'手動最高速度', 'm/s'),
    'autostart_mode': (str, 'lidar', [('none', u'不啟動'), ('lidar', u'手動模式'),
                                      ('mapping', u'建圖模式'), ('nav', u'導航模式')],
                       None, u'開機自動啟動', ''),
}
# Speed presets (gears) shown next to the drive controls; selecting one sets manual_speed.
GEARS = [('slow', u'慢', 0.15), ('mid', u'中', 0.3), ('fast', u'快', 0.5)]


class ConfigError(Exception):
    pass


class ConfigStore(object):
    def __init__(self, log_fn):
        self._log = log_fn
        self._lock = threading.Lock()
        self._values = dict((k, s[1]) for k, s in SCHEMA.items())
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
        typ, _, lo, hi, _, _ = SCHEMA[key]
        if typ is str:
            if value not in [c[0] for c in lo]:
                raise ConfigError(u'必須是：' + u'、'.join(c[1] for c in lo))
            return value
        try:
            v = typ(value)
        except (TypeError, ValueError):
            raise ConfigError(u'必須是數字')
        if typ is float and v != v:
            raise ConfigError(u'必須是數字')
        if v < lo or v > hi:
            raise ConfigError(u'範圍 %s – %s' % (lo, hi))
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
            if s[0] is str:
                out[k] = {'default': s[1], 'choices': [list(c) for c in s[2]], 'label': s[4]}
            else:
                out[k] = {'default': s[1], 'min': s[2], 'max': s[3], 'label': s[4], 'unit': s[5]}
        return out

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
                raise ConfigError(u'%s：%s' % (SCHEMA[k][4], e))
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
