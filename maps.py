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


# ============================================================================ manage maps
def _files(name):
    """yaml path and image path of a map (image may be missing)."""
    path = _path_for(name)
    img = None
    try:
        with open(path) as f:
            meta = yaml.safe_load(f) or {}
        img = meta.get('image') or None
        if img and not os.path.isabs(img):
            img = os.path.join(os.path.dirname(path), img)
    except Exception:
        pass
    return path, img


def _check_user_map(name):
    if not isinstance(name, str) or not (name in BUILTIN or NAME_RE.match(name)):
        raise MapError(400, u'地圖名稱不正確')
    if name in BUILTIN:
        raise MapError(409, u'「%s」是原始地圖，不能改名或刪除' % name, readonly=True)
    if not os.path.exists(_path_for(name)):
        raise MapError(404, u'找不到地圖「%s」' % name)


def rename(name, new_name):
    _check_user_map(name)
    if not isinstance(new_name, str) or not NAME_RE.match(new_name):
        raise MapError(400, u'新名稱只能用英文字母、數字、- 和 _（1–40 字）')
    if new_name in BUILTIN or os.path.exists(_path_for(new_name)):
        raise MapError(409, u'地圖「%s」已存在' % new_name)
    path, img = _files(name)
    new_path = _path_for(new_name)
    with open(path) as f:
        meta = yaml.safe_load(f) or {}
    if img and os.path.exists(img):
        new_img = os.path.join(MAPS_DIR, new_name + os.path.splitext(img)[1])
        os.rename(img, new_img)
        meta['image'] = os.path.basename(new_img)
    with open(new_path, 'w') as f:
        yaml.safe_dump(meta, f, default_flow_style=None, sort_keys=False)
    os.remove(path)
    if os.path.exists(_places_path(name)):
        os.rename(_places_path(name), _places_path(new_name))
    try:
        with open(SELECTED_FILE) as f:
            sel = json.load(f).get('selected')
    except Exception:
        sel = None
    if sel == name:
        select(new_name)
    return new_name


def delete(name):
    _check_user_map(name)
    path, img = _files(name)
    for p in (path, img, _places_path(name)):
        if p and os.path.exists(p):
            os.remove(p)
    try:
        with open(SELECTED_FILE) as f:
            sel = json.load(f).get('selected')
    except Exception:
        sel = None
    if sel == name:
        os.remove(SELECTED_FILE)        # back to the default map


def download_files(name):
    """[(arcname, path)] for a zip download."""
    if not isinstance(name, str) or not (name in BUILTIN or NAME_RE.match(name)):
        raise MapError(400, u'地圖名稱不正確')
    path, img = _files(name)
    if not os.path.exists(path):
        raise MapError(404, u'找不到地圖「%s」' % name)
    out = [(os.path.basename(path), path)]
    if img and os.path.exists(img):
        out.append((os.path.basename(img), img))
    if os.path.exists(_places_path(name)):
        out.append((os.path.basename(_places_path(name)), _places_path(name)))
    return out


# ============================================================================ saved places
# Per map: maps/<map>.places.json = [{"id", "name", "x", "y", "yaw"}] in the map frame.
PLACE_NAME_MAX = 30
MAX_PLACES = 100
_places_lock = threading.Lock()


def _places_path(name):
    return os.path.join(MAPS_DIR, name + '.places.json')


def list_places(map_name=None):
    map_name = map_name or selected()
    try:
        with open(_places_path(map_name)) as f:
            data = json.load(f)
        return [p for p in data if isinstance(p, dict) and 'id' in p]
    except Exception:
        return []


def _write_places(map_name, places):
    tmp = _places_path(map_name) + '.tmp'
    with open(tmp, 'w') as f:
        json.dump(places, f, ensure_ascii=False, indent=1)
    os.replace(tmp, _places_path(map_name))


def add_place(name, x, y, yaw):
    name = (name or '').strip() if isinstance(name, str) else ''
    if not name or len(name) > PLACE_NAME_MAX:
        raise MapError(400, u'地點名稱需為 1–%d 字' % PLACE_NAME_MAX)
    with _places_lock:
        m = selected()
        places = list_places(m)
        if len(places) >= MAX_PLACES:
            raise MapError(409, u'地點太多（最多 %d 個）' % MAX_PLACES)
        if any(p.get('name') == name for p in places):
            raise MapError(409, u'地點「%s」已存在' % name)
        p = {'id': '%x' % int(time.time() * 1000), 'name': name,
             'x': round(float(x), 3), 'y': round(float(y), 3), 'yaw': round(float(yaw), 3)}
        places.append(p)
        _write_places(m, places)
    return p


def delete_place(pid):
    with _places_lock:
        m = selected()
        places = list_places(m)
        keep = [p for p in places if p.get('id') != pid]
        if len(keep) == len(places):
            raise MapError(404, u'找不到這個地點')
        _write_places(m, keep)


def get_place(pid):
    for p in list_places():
        if p.get('id') == pid:
            return p
    raise MapError(404, u'找不到這個地點')
