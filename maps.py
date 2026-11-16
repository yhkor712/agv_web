"""Saved maps for the AGV web panel: list / save (from the live /map) / select for nav mode.

Maps live in ~/agv_web/maps/<name>.yaml + .pgm (nav2 map_server format). The original map
maps/mymap3.yaml is always listed as read-only 'mymap3'. The selection is stored in
maps/selected.json and turned into a Nav2 params file by nav_params_file() when nav starts.
"""
import json
import os
import re
import subprocess
import threading
import time

import yaml

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
MAPS_DIR = os.path.join(BASE_DIR, 'maps')
CONFIG_DIR = os.path.join(BASE_DIR, 'config')
SELECTED_FILE = os.path.join(MAPS_DIR, 'selected.json')
NAV_PARAMS_OUT = os.path.join(BASE_DIR, '.nav_params.yaml')
BUILTIN = {'mymap3': os.path.join(MAPS_DIR, 'mymap3.yaml')}
NAV_PARAMS_SRC = os.path.join(CONFIG_DIR, 'nav2_params.yaml')
BT_XML_KEYS = ('default_nav_to_pose_bt_xml', 'default_nav_through_poses_bt_xml')
DEFAULT_SELECTED = 'mymap3'
NAME_RE = re.compile(r'^[A-Za-z0-9_-]{1,40}$')
SAVE_TIMEOUT_S = 25.0

_save_lock = threading.Lock()


class MapError(Exception):
    def __init__(self, status, message, **extra):
        Exception.__init__(self, message)
        self.status = status
        self.message = message
        self.extra = extra  # extra JSON fields, e.g. exists=True / readonly=True on 409


def _path_for(name):
    if name in BUILTIN:
        return BUILTIN[name]
    return os.path.join(MAPS_DIR, name + '.yaml')


def _info(name, path):
    """Metadata for one map yaml, or None if unreadable."""
    try:
        with open(path) as f:
            meta = yaml.safe_load(f) or {}
        img = meta.get('image', '')
        if img and not os.path.isabs(img):
            img = os.path.join(os.path.dirname(path), img)
        width = height = None
        with open(img, 'rb') as f:  # PGM header: P5\n[# comments]\nW H\n255\n
            tokens = []
            while len(tokens) < 3:
                line = f.readline()
                if not line:
                    break
                line = line.split(b'#')[0]
                tokens.extend(line.split())
            if len(tokens) >= 3 and tokens[0] in (b'P5', b'P2'):
                width, height = int(tokens[1]), int(tokens[2])
        return {'name': name, 'path': path, 'created': os.path.getmtime(path),
                'width': width, 'height': height, 'resolution': float(meta.get('resolution', 0.05)),
                'builtin': name in BUILTIN}
    except Exception:
        return None


def selected():
    try:
        with open(SELECTED_FILE) as f:
            name = json.load(f).get('selected')
        if name and os.path.exists(_path_for(name)):
            return name
    except Exception:
        pass
    return DEFAULT_SELECTED


def list_maps():
    out = []
    for name, path in BUILTIN.items():
        i = _info(name, path)
        if i:
            out.append(i)
    if os.path.isdir(MAPS_DIR):
        for fn in os.listdir(MAPS_DIR):
            if fn.endswith('.yaml'):
                name = fn[:-5]
                if NAME_RE.match(name) and name not in BUILTIN:
                    i = _info(name, os.path.join(MAPS_DIR, fn))
                    if i:
                        out.append(i)
    out.sort(key=lambda m: m['created'], reverse=True)
    return out


def select(name):
    if not isinstance(name, str) or not (name in BUILTIN or NAME_RE.match(name)):
        raise MapError(400, u'地圖名稱不正確')
    if not os.path.exists(_path_for(name)):
        raise MapError(404, u'找不到地圖「%s」' % name)
    if not os.path.isdir(MAPS_DIR):
        os.makedirs(MAPS_DIR)
    with open(SELECTED_FILE, 'w') as f:
        json.dump({'selected': name}, f)
    return name


def save(name, overwrite=False, domain_id=None):
    """Save the live /map (from slam_toolbox) with nav2's map_saver_cli. Blocking (≤ ~25 s)."""
    if not isinstance(name, str) or not NAME_RE.match(name):
        raise MapError(400, u'地圖名稱只能用英文字母、數字、- 和 _（1–40 字）')
    if name in BUILTIN:
        raise MapError(409, u'「%s」是原始地圖，不能覆蓋，請換個名稱' % name, readonly=True)
    path = _path_for(name)
    if os.path.exists(path) and not overwrite:
        raise MapError(409, u'地圖「%s」已存在' % name, exists=True)
    if not _save_lock.acquire(False):
        raise MapError(409, u'正在儲存另一張地圖，請稍候')
    try:
        if not os.path.isdir(MAPS_DIR):
            os.makedirs(MAPS_DIR)
        env = dict(os.environ)
        if domain_id is not None:
            env['ROS_DOMAIN_ID'] = str(domain_id)
        base = os.path.join(MAPS_DIR, name)
        cmd = ['ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f', base,
               '--ros-args', '-p', 'save_map_timeout:=10.0']
        try:
            p = subprocess.run(cmd, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                               stderr=subprocess.STDOUT, timeout=SAVE_TIMEOUT_S, env=env)
            out = p.stdout.decode('utf-8', 'replace')
        except subprocess.TimeoutExpired:
            raise MapError(504, u'儲存地圖逾時（沒有收到 /map？）')
        if not (os.path.exists(base + '.yaml') and os.path.exists(base + '.pgm')):
            last = [l for l in out.strip().splitlines() if l.strip()][-1:] or ['']
            raise MapError(500, u'儲存地圖失敗：%s' % last[0][:200])
        info = _info(name, path)
        return info
    finally:
        _save_lock.release()


def nav_params_file(cfg=None):
    """Write config/nav2_params.yaml to .nav_params.yaml with map_server.yaml_filename -> the
    selected map and the bt_navigator BT XML paths made absolute. Returns the written path.
    Raises on failure (the source file alone has no map and relative BT paths)."""
    with open(NAV_PARAMS_SRC) as f:
        params = yaml.safe_load(f)
    ms = params.setdefault('map_server', {}).setdefault('ros__parameters', {})
    ms['yaml_filename'] = _path_for(selected())
    cfg = cfg or {}

    def section(*path):
        d = params
        for p in path:
            d = d.setdefault(p, {})
        return d

    # web-panel settings (config_store.py) override the file
    if 'nav_speed' in cfg:
        section('controller_server', 'ros__parameters', 'FollowPath')['desired_linear_vel'] = float(cfg['nav_speed'])
    if 'min_turn_radius' in cfg:
        section('planner_server', 'ros__parameters', 'GridBased')['minimum_turning_radius'] = float(cfg['min_turn_radius'])
    if all(k in cfg for k in ('initial_x', 'initial_y', 'initial_yaw')):
        section('amcl', 'ros__parameters')['initial_pose'] = {
            'x': float(cfg['initial_x']), 'y': float(cfg['initial_y']), 'z': 0.0, 'yaw': float(cfg['initial_yaw'])}
    bt = params.setdefault('bt_navigator', {}).setdefault('ros__parameters', {})
    for key in BT_XML_KEYS:
        if bt.get(key) and not os.path.isabs(bt[key]):
            bt[key] = os.path.join(CONFIG_DIR, bt[key])
    tmp = NAV_PARAMS_OUT + '.tmp'
    with open(tmp, 'w') as f:
        yaml.safe_dump(params, f, default_flow_style=False, sort_keys=False)
    os.replace(tmp, NAV_PARAMS_OUT)
    return NAV_PARAMS_OUT
