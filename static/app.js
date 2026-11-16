/* AGV web control — vanilla JS, no dependencies. See SPEC.md for the API contract. */
'use strict';
(function () {
  // ------------------------------------------------------------------ helpers
  const $ = (id) => document.getElementById(id);
  const isNum = (v) => typeof v === 'number' && Number.isFinite(v);
  const clamp = (v, a, b) => Math.min(b, Math.max(a, v));
  const normAngle = (a) => Math.atan2(Math.sin(a), Math.cos(a));
  const r3 = (v) => Math.round(v * 1000) / 1000;
  const fmt = (v, d, unit) => (isNum(v) ? v.toFixed(d) + (unit ? ' ' + unit : '') : '—');
  const deg = (rad) => (isNum(rad) ? (rad * 180 / Math.PI).toFixed(1) + '°' : '—');
  const nowS = () => Date.now() / 1000;
  const isPose = (p) => !!p && isNum(p.x) && isNum(p.y);

  function setText(el, txt) {
    if (el && el.textContent !== txt) el.textContent = txt;
  }
  function setCls(el, cls) {
    if (el && el.className !== cls) el.className = cls;
  }
  function fmtDuration(s) {
    if (!isNum(s) || s < 0) return '—';
    s = Math.floor(s);
    const h = Math.floor(s / 3600), m = Math.floor((s % 3600) / 60), sec = s % 60;
    const pad = (n) => String(n).padStart(2, '0');
    return h ? h + ':' + pad(m) + ':' + pad(sec) : m + ':' + pad(sec);
  }
  function fmtClock(t) {
    if (!isNum(t)) return '--:--:--';
    const d = new Date(t * 1000);
    const pad = (n) => String(n).padStart(2, '0');
    return pad(d.getHours()) + ':' + pad(d.getMinutes()) + ':' + pad(d.getSeconds());
  }

  // ------------------------------------------------------------------ app state
  const S = {
    config: null,
    limits: { manual_v: 0.5, manual_w: 1.5 },
    // steering geometry (server config): stick position -> front-wheel angle -> yaw rate
    steer: { wheelbase: 0.15, max_angle: 0.31, v_min: 0.05 },
    state: null,
    scan: null,
    scanAt: 0,            // performance.now() of last scan
    map: null,            // {w,h,res,ox,oy,oyaw,data,canvas}
    plan: [],
    waypoints: [],        // being edited
    sentWaypoints: [],    // last executed list (for display while running)
    pendingGoal: null,    // {x,y,yaw,at} shown until the backend reports it
    places: [],           // saved places of the selected map (places.js)
    tool: 'pan',
    follow: false,
    viewMode: 'auto',     // auto | map | lidar
    connState: 'connecting',
    epoch: null,          // latest estop_epoch seen from the server (state / config / stop / 409)
    placedAt: 0,          // performance.now() of the last pose or laser_pose (scan placeable on the map)
    stateRecvAt: 0,       // Date.now() of the last state message
  };
  const SCAN_STALE_MS = 2500;
  const STATE_STALE_MS = 3000;     // no state for this long -> don't draw the robot at an old pose
  const UNPLACED_MS = 2000;        // scans without any pose for this long -> auto view switches to lidar
  const NAV_LABEL = {
    idle: '閒置', sending: '傳送中', active: '導航中', succeeded: '已抵達',
    aborted: '失敗', canceled: '已取消', rejected: '被拒絕',
  };
  // Fallback labels; `config.profile_info[name].label` from the backend wins (procLabel).
  const PROC_LABEL = { lidar: '手動模式（光達＋底盤）', mapping: '建圖模式', nav: '導航模式' };
  function procLabel(name) {
    const info = S.config && S.config.profile_info && S.config.profile_info[name];
    const l = info && typeof info.label === 'string' ? info.label.trim() : '';
    return l || PROC_LABEL[name] || name;
  }

  // ------------------------------------------------------------------ toasts
  const toastRecent = new Map();
  function toast(msg, kind, ms) {
    kind = kind || 'error';
    msg = String(msg == null ? '' : msg).trim() || '未知錯誤';
    const key = kind + '|' + msg;
    const now = Date.now();
    if (toastRecent.has(key) && now - toastRecent.get(key) < 2500) return;
    toastRecent.set(key, now);
    const box = $('toasts');
    const el = document.createElement('div');
    el.className = 'toast ' + kind;
    el.textContent = msg;
    el.addEventListener('click', () => el.remove());
    box.appendChild(el);
    while (box.children.length > 4) box.firstChild.remove();
    setTimeout(() => {
      el.classList.add('out');
      setTimeout(() => el.remove(), 350);
    }, ms || (kind === 'error' ? 5000 : 2200));
  }

  // ------------------------------------------------------------------ HTTP API
  // Relative URLs so the page works behind any prefix / proxy.
  async function api(path, body, opts) {
    opts = opts || {};
    const ctrl = typeof AbortController !== 'undefined' ? new AbortController() : null;
    if (ctrl && opts.track) opts.track(ctrl);
    const timer = setTimeout(() => ctrl && ctrl.abort(), opts.timeout || 8000);
    try {
      const init = {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify(body === undefined ? {} : body),
        cache: 'no-store',
        signal: ctrl ? ctrl.signal : undefined,
      };
      if (opts.keepalive) init.keepalive = true;   // survives page unload / tab close
      const res = await fetch(path, init);
      let data = null;
      try { data = await res.json(); } catch (e) { /* non-JSON */ }
      if (!res.ok || !data || data.ok === false) {
        const msg = (data && data.message) || ('HTTP ' + res.status + (res.statusText ? ' ' + res.statusText : ''));
        if (!opts.quiet) toast(msg, 'error');
        return { ok: false, message: msg, status: res.status, data: data };
      }
      if (opts.okMsg) toast(data.message && data.message !== 'ok' ? data.message : opts.okMsg, 'ok');
      return { ok: true, data: data };
    } catch (e) {
      const msg = e && e.name === 'AbortError' ? '請求逾時：' + path : '網路錯誤：無法連線到伺服器';
      if (!opts.quiet) toast(msg, 'error');
      return { ok: false, message: msg };
    } finally {
      clearTimeout(timer);
    }
  }

  async function loadConfig() {
    try {
      const res = await fetch('api/config', { cache: 'no-store' });
      const d = await res.json();
      if (d && d.ok !== false) onConfig(d);
    } catch (e) { /* SSE will deliver config too */ }
  }

  // GET with a timeout; same result shape as api().
  async function getJSON(path, timeout) {
    const ctrl = typeof AbortController !== 'undefined' ? new AbortController() : null;
    const timer = setTimeout(() => ctrl && ctrl.abort(), timeout || 8000);
    try {
      const res = await fetch(path, { cache: 'no-store', signal: ctrl ? ctrl.signal : undefined });
      let data = null;
      try { data = await res.json(); } catch (e) { /* non-JSON */ }
      if (!res.ok || !data || data.ok === false) {
        return { ok: false, status: res.status, data: data, message: (data && data.message) || ('HTTP ' + res.status) };
      }
      return { ok: true, data: data };
    } catch (e) {
      return { ok: false, message: e && e.name === 'AbortError' ? '請求逾時' : '網路錯誤：無法連線到伺服器' };
    } finally {
      clearTimeout(timer);
    }
  }

  // ------------------------------------------------------------------ SSE
  let es = null, retry = 0, retryTimer = null, nextRetryAt = 0, lastMsgAt = 0;
  const SSE_TYPES = ['config', 'state', 'scan', 'map', 'plan', 'log'];

  function connect() {
    clearTimeout(retryTimer);
    retryTimer = null;
    if (es) { try { es.close(); } catch (e) { /* ignore */ } es = null; }
    setConn('connecting');
    let src;
    try {
      src = new EventSource('api/stream');
    } catch (e) {
      scheduleReconnect();
      return;
    }
    es = src;
    lastMsgAt = Date.now();
    src.onopen = () => {
      if (es !== src) return;
      retry = 0;
      lastMsgAt = Date.now();
      setConn('open');
    };
    src.onerror = () => {
      if (es !== src) return;
      src.close();
      es = null;
      scheduleReconnect();
    };
    SSE_TYPES.forEach((type) => {
      src.addEventListener(type, (ev) => {
        if (es !== src) return;
        lastMsgAt = Date.now();
        if (S.connState !== 'open') setConn('open');
        let d;
        try { d = JSON.parse(ev.data); } catch (e) { return; }
        if (d == null) return;
        try {
          HANDLERS[type](d);
        } catch (e) {
          console.error('handler ' + type, e);
        }
      });
    });
  }
  function scheduleReconnect() {
    const delay = Math.min(15000, 500 * Math.pow(2, retry)) + Math.random() * 400;
    retry = Math.min(retry + 1, 6);
    nextRetryAt = Date.now() + delay;
    setConn('retry');
    retryTimer = setTimeout(connect, delay);
  }
  // Watchdog: state arrives at 5 Hz, so 6 s of silence means the stream is dead.
  setInterval(() => {
    if (es && S.connState === 'open' && Date.now() - lastMsgAt > 6000) {
      es.close();
      es = null;
      scheduleReconnect();
    }
    if (S.connState === 'retry') renderConn();
    updateProcs();      // uptime ticks
    // redraw when scan / pose / view freshness flips (nothing else may trigger a frame then)
    const k = [scanFresh(), !!robotPose(), isLidarView()].join('|');
    if (k !== lastFreshKey) {
      lastFreshKey = k;
      markDirty();
    }
  }, 1000);
  let lastFreshKey = '';

  function setConn(st) {
    S.connState = st;
    renderConn();
    renderDriveBlock();      // lost connection = no driving
  }
  function renderConn() {
    const el = $('conn');
    el.dataset.state = S.connState;
    let t;
    if (S.connState === 'open') t = '已連線';
    else if (S.connState === 'connecting') t = '連線中…';
    else t = '重新連線 ' + Math.max(0, Math.ceil((nextRetryAt - Date.now()) / 1000)) + ' 秒';
    setText($('connText'), t);
    setText($('stConn'), S.connState === 'open' ? '已連線 (SSE)' : (S.connState === 'connecting' ? '連線中…' : '中斷，重新連線中…'));
    setCls($('stConn'), S.connState === 'open' ? 'good' : 'bad');
  }
  // Reconnect immediately when the phone comes back to the page / network returns.
  window.addEventListener('online', () => { if (!es) { retry = 0; connect(); } });

  // ------------------------------------------------------------------ handlers
  const HANDLERS = {
    config: onConfig,
    state: onState,
    scan: onScan,
    map: onMap,
    plan: onPlan,
    log: onLog,
  };

  function onConfig(d) {
    S.config = d;
    setTimeout(() => window.dispatchEvent(new CustomEvent('agv:config', { detail: d })), 0);
    adoptEpoch(d.estop_epoch);
    const lim = d.limits || {};
    if (isNum(lim.manual_v) && lim.manual_v > 0) S.limits.manual_v = lim.manual_v;
    if (isNum(lim.manual_w) && lim.manual_w > 0) S.limits.manual_w = lim.manual_w;
    const sg = d.steer || {};
    ['wheelbase', 'max_angle', 'v_min'].forEach((k) => { if (isNum(sg[k]) && sg[k] > 0) S.steer[k] = sg[k]; });
    setText($('limitsText'), S.limits.manual_v.toFixed(2) + ' m/s · ' + S.limits.manual_w.toFixed(2) + ' rad/s');
    setText($('stDomain'), d.domain_id != null ? String(d.domain_id) : '—');
    buildProcRows();
    updateHint();
  }

  let lastDrawKey = '';
  function onState(d) {
    S.state = d;
    adoptEpoch(d.estop_epoch);
    if (isPose(d.pose)) S.placedAt = performance.now();
    updateStatus();
    updateProcs();
    // only redraw the canvas when something drawn actually changed
    const nav = d.nav || {};
    const p = isPose(d.pose) ? d.pose : null;
    const key = [
      p ? [r3(p.x), r3(p.y), r3(p.yaw)].join(',') : '-',
      nav.status, nav.kind, nav.waypoint_index,
      nav.goal ? [nav.goal.x, nav.goal.y, nav.goal.yaw].join(',') : '-',
    ].join('|');
    if (key !== lastDrawKey) {
      lastDrawKey = key;
      if (S.pendingGoal && nav.goal) S.pendingGoal = null;
      markDirty();
    }
    renderDriveBlock();
    window.dispatchEvent(new CustomEvent('agv:state', { detail: d }));
  }

  function onScan(d) {
    if (!Array.isArray(d.ranges)) return;
    S.scan = d;
    S.scanAt = performance.now();
    if (isPose(d.laser_pose)) S.placedAt = S.scanAt;
    markDirty();
  }

  // `points: []` (cleared / goal finished / nav stopped) removes the drawn plan.
  function onPlan(d) {
    const pts = Array.isArray(d.points) ? d.points.filter((p) => Array.isArray(p) && isNum(p[0]) && isNum(p[1])) : [];
    S.plan = pts;
    markDirty();
  }

  function onMap(d) {
    const w = d.width | 0, h = d.height | 0;
    const res = Number(d.resolution);
    if (!w || !h || !isNum(res) || res <= 0 || typeof d.data_b64 !== 'string') {
      return;
    }
    let bin;
    try { bin = atob(d.data_b64); } catch (e) { toast('地圖資料解碼失敗'); return; }
    const n = w * h;
    if (bin.length !== n) console.warn('map: expected ' + n + ' bytes, got ' + bin.length);
    const data = new Uint8Array(n);
    const nb = Math.min(n, bin.length);
    for (let i = 0; i < nb; i++) data[i] = bin.charCodeAt(i);
    for (let i = nb; i < n; i++) data[i] = 255;
    const o = d.origin || {};
    const prev = S.map;
    const m = {
      w: w, h: h, res: res,
      ox: isNum(o.x) ? o.x : 0, oy: isNum(o.y) ? o.y : 0, oyaw: isNum(o.yaw) ? o.yaw : 0,
      data: data,
      // keep the offscreen canvas / ImageData when the size is unchanged (mapping re-sends every ~2 s)
      canvas: prev && prev.w === w && prev.h === h ? prev.canvas : null,
      img: prev && prev.w === w && prev.h === h ? prev.img : null,
    };
    S.map = m;
    buildMapImage();
    // View policy (the view is in world coordinates, so a growing map never moves on screen):
    //  - fit on the first map, or when a *different* map arrives (another frame / map file);
    //  - while the user has not panned/zoomed (and is not following), re-fit with headroom
    //    only when the growing map no longer fits in the view -> rare, no jump every 2 s;
    //  - once the user has moved the view (or follows the robot), never touch it.
    if (!prev || !V.map.init) fitMap();
    else if (differentMap(prev, m)) { if (!S.follow) fitMap(); }
    else if (!V.map.user && !S.follow && !mapInView(m)) fitMap(0.8);
    setText($('stMap'), w + '×' + h + ' @ ' + res + ' m（' + (w * res).toFixed(1) + '×' + (h * res).toFixed(1) + ' m）');
    updateMapSave();
    markDirty();
  }
  // world-aligned bounding box of a map
  function mapBox(m) {
    const c = Math.cos(m.oyaw), s = Math.sin(m.oyaw);
    const mw = m.w * m.res, mh = m.h * m.res;
    const xs = [0, mw * c, mw * c - mh * s, -mh * s].map((v) => m.ox + v);
    const ys = [0, mw * s, mw * s + mh * c, mh * c].map((v) => m.oy + v);
    return { x0: Math.min.apply(null, xs), x1: Math.max.apply(null, xs), y0: Math.min.apply(null, ys), y1: Math.max.apply(null, ys) };
  }
  // A growing SLAM map only gets bigger and keeps covering its old area. Anything else
  // (smaller, other resolution/rotation, or mostly disjoint) is treated as another map.
  function differentMap(a, b) {
    if (Math.abs(a.res - b.res) > 1e-9 || Math.abs(a.oyaw - b.oyaw) > 1e-3) return true;
    if (b.w < a.w || b.h < a.h) return true;
    const A = mapBox(a), B = mapBox(b);
    const ix = Math.max(0, Math.min(A.x1, B.x1) - Math.max(A.x0, B.x0));
    const iy = Math.max(0, Math.min(A.y1, B.y1) - Math.max(A.y0, B.y0));
    const areaA = (A.x1 - A.x0) * (A.y1 - A.y0);
    return areaA <= 0 || (ix * iy) / areaA < 0.5;
  }
  function mapInView(m) {
    const v = V.map, b = mapBox(m);
    const hw = W / 2 / v.scale, hh = H / 2 / v.scale;
    return b.x0 >= v.cx - hw && b.x1 <= v.cx + hw && b.y0 >= v.cy - hh && b.y1 <= v.cy + hh;
  }

  // ------------------------------------------------------------------ log panel
  const LOG_MAX = 300;
  const logEl = $('log');
  const logSeen = new Set();
  const logKeys = [];
  let logScrollPending = false;
  function onLog(d) {
    const text = d.text == null ? '' : String(d.text);
    const key = d.t + '|' + d.source + '|' + text;
    if (logSeen.has(key)) return;           // the stream replays the last 100 lines on reconnect
    logSeen.add(key);
    logKeys.push(key);
    const level = d.level === 'warn' || d.level === 'error' ? d.level : 'info';
    const src = typeof d.source === 'string' ? d.source : '?';
    const line = document.createElement('div');
    line.className = 'ln ' + level;
    line.dataset.src = src;
    const ts = document.createElement('span');
    ts.className = 'ts';
    ts.textContent = fmtClock(d.t) + ' ';
    const s = document.createElement('span');
    s.className = 'src';
    s.textContent = '[' + src + '] ';
    line.appendChild(ts);
    line.appendChild(s);
    line.appendChild(document.createTextNode(text));
    logEl.appendChild(line);
    while (logEl.children.length > LOG_MAX) logEl.firstChild.remove();
    while (logKeys.length > LOG_MAX * 2) logSeen.delete(logKeys.shift());
    if ($('logAuto').checked && !logScrollPending) {
      logScrollPending = true;
      requestAnimationFrame(() => {
        logScrollPending = false;
        logEl.scrollTop = logEl.scrollHeight;
      });
    }
  }
  $('logFilter').addEventListener('change', (e) => {
    logEl.dataset.filter = e.target.value;
    if ($('logAuto').checked) logEl.scrollTop = logEl.scrollHeight;
  });
  $('logClear').addEventListener('click', () => { logEl.textContent = ''; });
  $('logAuto').addEventListener('change', (e) => { if (e.target.checked) logEl.scrollTop = logEl.scrollHeight; });

  // ------------------------------------------------------------------ process panel
  const procRows = {};
  const procPending = {};
  // Order: config.profiles (backend order, e.g. lidar, mapping, nav); before the config has
  // arrived, the built-in defaults. Anything else that shows up in state.procs goes last.
  function procNames() {
    const names = [];
    const prof = S.config && Array.isArray(S.config.profiles) ? S.config.profiles : [];
    prof.forEach((p) => {
      const n = typeof p === 'string' ? p : (p && p.name);
      if (n && names.indexOf(n) < 0) names.push(n);
    });
    if (!names.length) names.push('lidar', 'mapping', 'nav');
    const procs = S.state && S.state.procs ? Object.keys(S.state.procs) : [];
    procs.forEach((n) => { if (names.indexOf(n) < 0) names.push(n); });
    return names;
  }
  function buildProcRows() {
    const list = $('procList');
    const names = procNames();
    // drop default rows the backend doesn't know (e.g. an older backend without `mapping`)
    if (S.config && Array.isArray(S.config.profiles)) {
      Object.keys(procRows).forEach((n) => {
        if (names.indexOf(n) < 0) { procRows[n].row.remove(); delete procRows[n]; }
      });
    }
    names.forEach((name) => {
      if (procRows[name]) {
        setText(procRows[name].row.querySelector('.nm'), procLabel(name));
        list.appendChild(procRows[name].row);   // re-append = keep the backend's order
        return;
      }
      const row = document.createElement('div');
      row.className = 'proc';
      row.innerHTML =
        '<div class="proc-name"><span class="dot"></span><span class="nm"></span></div>' +
        '<div class="proc-meta">—</div>' +
        '<div class="proc-err" hidden></div>' +
        '<div class="proc-btns"><button type="button" class="btn primary start">啟動</button>' +
        '<button type="button" class="btn danger stop">停止</button></div>';
      row.dataset.name = name;
      row.querySelector('.nm').textContent = procLabel(name);
      const startBtn = row.querySelector('.start');
      const stopBtn = row.querySelector('.stop');
      startBtn.addEventListener('click', () => procAction(name, 'start'));
      stopBtn.addEventListener('click', () => procAction(name, 'stop'));
      list.appendChild(row);
      procRows[name] = { row: row, meta: row.querySelector('.proc-meta'), err: row.querySelector('.proc-err'), start: startBtn, stop: stopBtn };
    });
    updateProcs();
  }
  const PHASES = ['stopped', 'starting', 'running', 'stopping'];
  function procPhase(p) {
    if (p && PHASES.indexOf(p.phase) >= 0) return p.phase;
    return p && p.running ? 'running' : 'stopped';     // backend without `phase`
  }
  // R3: start/stop return at once ("啟動中…"/"停止中…") and the work runs in the background.
  // Keep the row busy locally until the state stream acknowledges the new phase.
  async function procAction(name, op) {
    const procs = S.state && S.state.procs ? S.state.procs : {};
    const p0 = procs[name] || {};
    procPending[name] = { op: op, sent: false, until: Infinity, err0: p0.last_error || null };
    updateProcs();
    const r = await api('api/process/' + encodeURIComponent(name) + '/' + op, {}, {
      okMsg: (op === 'start' ? '啟動中…' : '停止中…') + procLabel(name),
      timeout: 8000,
    });
    const pend = procPending[name];
    if (pend && pend.op === op) {
      if (!r.ok) procPending[name] = null;
      else {
        pend.sent = true;
        // the other profile may have to stop first (SIGINT -> SIGTERM 5 s -> SIGKILL 10 s)
        pend.until = Date.now() + 15000;
      }
    }
    updateProcs();
  }
  function updateProcs() {
    const st = S.state;
    const procs = st && st.procs ? st.procs : {};
    const tNow = st && isNum(st.t) ? st.t + (Date.now() - (S.stateRecvAt || Date.now())) / 1000 : nowS();
    if (st && Object.keys(procs).some((n) => !procRows[n])) buildProcRows();
    Object.keys(procRows).forEach((name) => {
      const r = procRows[name];
      const p = procs[name] || {};
      const phase = procPhase(p);
      const lastErr = p.last_error == null || p.last_error === '' ? null : String(p.last_error);
      let pend = procPending[name];
      if (pend && pend.sent) {
        const acked = pend.op === 'start'
          ? (phase === 'starting' || phase === 'running')
          : (phase === 'stopping' || phase === 'stopped');
        if (acked || (lastErr && lastErr !== pend.err0) || Date.now() > pend.until) {
          procPending[name] = pend = null;
        }
      }
      const shown = pend ? (pend.op === 'start' ? 'starting' : 'stopping') : phase;
      r.row.dataset.phase = st || pend ? shown : '';
      r.row.classList.toggle('running', shown === 'running');
      let meta;
      if (shown === 'starting') meta = '啟動中…' + (p.pid != null && phase === 'starting' ? ' · pid ' + p.pid : '');
      else if (shown === 'stopping') meta = '停止中…';
      else if (!st) meta = '—';
      else if (shown === 'running') {
        meta = '執行中' + (p.pid != null ? ' · pid ' + p.pid : '') +
          (isNum(p.since) ? ' · ' + fmtDuration(tNow - p.since) : '');
      } else if (p.exit_code != null) {
        meta = '已停止 · 結束碼 ' + p.exit_code;
      } else meta = '已停止';
      setText(r.meta, meta);
      r.meta.classList.toggle('bad', shown === 'stopped' && p.exit_code != null && p.exit_code !== 0);
      r.err.hidden = !lastErr;
      setText(r.err, lastErr ? '錯誤：' + lastErr : '');
      if (lastErr) r.err.title = lastErr;
      const busy = shown === 'starting' || shown === 'stopping';
      r.start.disabled = busy || shown === 'running';
      r.stop.disabled = busy || shown === 'stopped';
    });
    if (st) {
      // the mapping session ended -> a map may have been saved meanwhile (other client): refresh
      const mp = procPhase(procs.mapping);
      if (lastMappingPhase && lastMappingPhase !== 'stopped' && mp === 'stopped') loadMaps();
      lastMappingPhase = mp;
    }
    updateMapSave();
  }
  let lastMappingPhase = null;
  function mappingRunning() {
    return !!(S.state && S.state.procs && procPhase(S.state.procs.mapping) === 'running') &&
      Date.now() - S.stateRecvAt < STATE_STALE_MS;
  }

  // ------------------------------------------------------------------ map management (Revision 3)
  const MAP_NAME_RE = /^[A-Za-z0-9_-]{1,40}$/;
  const ORIGINAL_MAP = 'mymap3';
  const MAPS = { list: [], selected: null, loaded: false, loading: false, error: '', saving: false, selecting: null, reloadAgain: false };
  const mapNameEl = $('mapName'), mapSaveBtn = $('mapSaveBtn'), mapSaveMsg = $('mapSaveMsg');

  function fmtDateTime(t) {
    if (!isNum(t) || t <= 0) return '—';
    const d = new Date(t * 1000);
    const pad = (n) => String(n).padStart(2, '0');
    return d.getFullYear() + '-' + pad(d.getMonth() + 1) + '-' + pad(d.getDate()) + ' ' + pad(d.getHours()) + ':' + pad(d.getMinutes());
  }
  function mapSizeText(m) {
    const w = Number(m.width), h = Number(m.height), r = Number(m.resolution);
    if (!(w > 0 && h > 0 && r > 0)) return '—';
    return (w * r).toFixed(1) + ' × ' + (h * r).toFixed(1) + ' m';
  }

  async function loadMaps() {
    if (MAPS.loading) { MAPS.reloadAgain = true; return; }
    MAPS.loading = true;
    renderMapList();
    const r = await getJSON('api/maps', 10000);
    MAPS.loading = false;
    if (r.ok) {
      const d = r.data;
      MAPS.list = Array.isArray(d.maps) ? d.maps.filter((m) => m && typeof m.name === 'string') : [];
      MAPS.selected = typeof d.selected === 'string' ? d.selected : null;
      MAPS.loaded = true;
      MAPS.error = '';
    } else {
      MAPS.error = r.message || '未知錯誤';
    }
    renderMapList();
    updateMapSave();
    if (MAPS.reloadAgain) { MAPS.reloadAgain = false; loadMaps(); }
  }

  function renderMapList() {
    const box = $('mapList');
    box.setAttribute('aria-busy', String(MAPS.loading));
    box.textContent = '';
    if (!MAPS.loaded) {
      const p = document.createElement('div');
      p.className = 'map-empty' + (MAPS.error ? ' bad' : '');
      p.textContent = MAPS.error ? '無法取得地圖清單：' + MAPS.error : '載入中…';
      box.appendChild(p);
      return;
    }
    if (MAPS.error) {
      const p = document.createElement('div');
      p.className = 'map-empty bad';
      p.textContent = '更新失敗：' + MAPS.error + '（顯示上次的清單）';
      box.appendChild(p);
    }
    if (!MAPS.list.length) {
      const p = document.createElement('div');
      p.className = 'map-empty';
      p.textContent = '沒有地圖';
      box.appendChild(p);
      return;
    }
    MAPS.list.forEach((m) => {
      const sel = m.name === MAPS.selected;
      const row = document.createElement('div');
      row.className = 'map-item' + (sel ? ' selected' : '');
      const info = document.createElement('div');
      info.className = 'map-info';
      const nm = document.createElement('div');
      nm.className = 'map-name';
      const t = document.createElement('span');
      t.className = 'map-title';
      t.textContent = m.name;
      t.title = m.path || m.name;
      nm.appendChild(t);
      if (m.name === ORIGINAL_MAP) {
        const b = document.createElement('span');
        b.className = 'badge';
        b.textContent = '原始';
        nm.appendChild(b);
      }
      if (sel) {
        const b = document.createElement('span');
        b.className = 'badge sel';
        b.textContent = '導航使用中';
        nm.appendChild(b);
      }
      const meta = document.createElement('div');
      meta.className = 'map-meta';
      meta.textContent = fmtDateTime(m.created) + ' · ' + mapSizeText(m);
      info.appendChild(nm);
      info.appendChild(meta);
      const btn = document.createElement('button');
      btn.type = 'button';
      btn.className = 'btn small' + (sel ? '' : ' primary');
      btn.textContent = sel ? '使用中' : (MAPS.selecting === m.name ? '設定中…' : '設為導航地圖');
      btn.disabled = sel || MAPS.selecting !== null;
      btn.addEventListener('click', () => selectMap(m.name));
      // download / rename / delete (the original map can only be downloaded)
      const acts = document.createElement('div');
      acts.className = 'map-acts';
      const act = (label, title, fn, cls) => {
        const b = document.createElement('button');
        b.type = 'button';
        b.className = 'btn small ' + (cls || '');
        b.textContent = label;
        b.title = title;
        b.addEventListener('click', fn);
        acts.appendChild(b);
      };
      act('下載', '下載地圖（zip）', () => { window.location.href = 'api/map/download/' + encodeURIComponent(m.name); });
      if (!m.builtin) {
        act('改名', '修改地圖名稱', async () => {
          const nn = window.prompt('新的地圖名稱（英文字母、數字、- 和 _）', m.name);
          if (!nn || nn === m.name) return;
          const r = await api('api/map/rename', { name: m.name, new_name: nn.trim() }, { okMsg: '已改名為「' + nn.trim() + '」' });
          if (r.ok) loadMaps();
        });
        act('刪除', '刪除這張地圖', async () => {
          if (!window.confirm('確定要刪除地圖「' + m.name + '」？（連同它的常用地點）')) return;
          const r = await api('api/map/delete', { name: m.name }, { okMsg: '地圖「' + m.name + '」已刪除' });
          if (r.ok) loadMaps();
        }, 'danger');
      }
      const side = document.createElement('div');
      side.className = 'map-side';
      side.appendChild(btn);
      side.appendChild(acts);
      row.appendChild(info);
      row.appendChild(side);
      box.appendChild(row);
    });
    window.dispatchEvent(new CustomEvent('agv:maps', { detail: { selected: MAPS.selected } }));
  }

  async function selectMap(name) {
    if (MAPS.selecting) return;
    MAPS.selecting = name;
    renderMapList();
    const r = await api('api/map/select', { name: name }, { timeout: 10000 });
    MAPS.selecting = null;
    if (r.ok) {
      const d = r.data || {};
      if (typeof d.selected === 'string') MAPS.selected = d.selected;
      const msg = d.message && d.message !== 'ok' ? String(d.message) : '已設為導航地圖：' + name;
      toast(msg, 'ok', /重新|重啟|restart/i.test(msg) ? 7000 : 3500);
    }
    renderMapList();
    loadMaps();
  }

  // returns '' when ok, otherwise the reason (shown under the input)
  function nameProblem(name) {
    if (!name) return '請輸入地圖名稱';
    if (name.length > 40) return '名稱最多 40 個字元';
    if (!MAP_NAME_RE.test(name)) return '名稱只能用英文字母、數字、底線 _ 和減號 -（不可有空白或中文）';
    if (name === ORIGINAL_MAP) return ORIGINAL_MAP + ' 是原始地圖（唯讀），請換一個名稱';
    return '';
  }
  let saveMsgOverride = null;   // {text, kind} after a save attempt, until the input changes
  function updateMapSave() {
    if (!mapSaveBtn) return;
    const running = mappingRunning();
    const name = mapNameEl.value.trim();
    mapSaveBtn.disabled = MAPS.saving || !running;
    mapNameEl.disabled = MAPS.saving;
    setText(mapSaveBtn, MAPS.saving ? '儲存中…' : '儲存');
    mapSaveBtn.classList.toggle('busy', MAPS.saving);
    let text = '', kind = '';
    if (MAPS.saving) { text = '正在儲存「' + MAPS.saving + '」，約需 15 秒，請勿關閉頁面…'; kind = 'warnc'; }
    else if (saveMsgOverride) { text = saveMsgOverride.text; kind = saveMsgOverride.kind; }
    else if (name && nameProblem(name)) { text = nameProblem(name); kind = 'bad'; }
    else if (!running) { text = '需先啟動「' + procLabel('mapping') + '」才能儲存地圖'; kind = ''; }
    else {
      const m = S.map;
      text = '建圖中' + (m ? '：目前地圖 ' + (m.w * m.res).toFixed(1) + ' × ' + (m.h * m.res).toFixed(1) + ' m' : '，尚未收到地圖');
      kind = 'good';
    }
    setText(mapSaveMsg, text);
    setCls(mapSaveMsg, 'field-msg' + (kind ? ' ' + kind : ''));
    mapNameEl.setAttribute('aria-invalid', String(!!(name && nameProblem(name))));
  }

  async function saveMap(overwrite) {
    if (MAPS.saving) return;
    const name = mapNameEl.value.trim();
    saveMsgOverride = null;
    const prob = nameProblem(name);
    if (prob) {
      saveMsgOverride = { text: prob, kind: 'bad' };
      updateMapSave();
      mapNameEl.focus();
      return;
    }
    if (!mappingRunning()) {
      saveMsgOverride = { text: '建圖模式未在執行，無法儲存', kind: 'bad' };
      updateMapSave();
      return;
    }
    MAPS.saving = name;
    updateMapSave();
    const body = overwrite ? { name: name, overwrite: true } : { name: name };
    const r = await api('api/map/save', body, { quiet: true, timeout: 30000 });   // saving takes up to ~15 s
    MAPS.saving = false;
    if (r.ok) {
      const d = r.data || {};
      const msg = d.message && d.message !== 'ok' ? String(d.message) : '已儲存地圖：' + name;
      saveMsgOverride = { text: msg, kind: 'good' };
      toast(msg, 'ok', 3500);
      updateMapSave();
      loadMaps();
      return;
    }
    const d = r.data || {};
    // 409 means either "mapping not running" or "name exists". Treat it as "exists" when the
    // backend says so (exists flag / message) or when the list already has that name.
    const exists = r.status === 409 && (d.exists === true || /已存在|exist/i.test(r.message || '') ||
      (MAPS.list.some((m) => m.name === name) && mappingRunning()));
    if (exists && !overwrite) {
      updateMapSave();
      if (window.confirm('地圖「' + name + '」已存在，要覆寫嗎？\n（舊的地圖會被取代，無法復原）')) {
        saveMap(true);
        return;
      }
      saveMsgOverride = { text: '未儲存：名稱「' + name + '」已存在，請換一個名稱', kind: 'bad' };
      updateMapSave();
      return;
    }
    saveMsgOverride = { text: '儲存失敗：' + (r.message || '未知錯誤'), kind: 'bad' };
    toast('儲存地圖失敗：' + (r.message || '未知錯誤'));
    updateMapSave();
  }

  $('mapSaveForm').addEventListener('submit', (e) => {
    e.preventDefault();
    saveMap(false);
  });
  mapNameEl.addEventListener('input', () => { saveMsgOverride = null; updateMapSave(); });
  $('mapsRefresh').addEventListener('click', () => loadMaps());

  // ------------------------------------------------------------------ status panel
  function onOff(el, v, onTxt, offTxt) {
    setText(el, v == null ? '—' : (v ? onTxt : offTxt));
    setCls(el, v == null ? '' : (v ? 'good' : 'bad'));
  }
  function updateStatus() {
    const st = S.state || {};
    if (S.state) S.stateRecvAt = Date.now();
    setText($('stEpoch'), S.epoch == null ? '—' : String(S.epoch));
    const nav = st.nav || {};
    onOff($('stRos'), st.ros_ok, '正常', '未就緒');
    onOff($('stNav2'), nav.nav2_active, '啟用', '未啟用');
    onOff($('stLoc'), nav.localization_active, '啟用', '未啟用');

    const status = nav.status || 'idle';
    let navTxt = NAV_LABEL[status] || status;
    if (nav.kind === 'waypoints') {
      navTxt += ' · 路徑點';
      if (isNum(nav.waypoint_index) && isNum(nav.waypoint_total)) navTxt += ' ' + (nav.waypoint_index + 1) + '/' + nav.waypoint_total;
    } else if (nav.kind === 'goal') navTxt += ' · 單一目標';
    if (isNum(nav.recoveries) && nav.recoveries > 0) navTxt += ' · 恢復 ' + nav.recoveries + ' 次';
    setText($('stNav'), navTxt);
    setCls($('stNav'), status === 'succeeded' ? 'good' : (status === 'aborted' || status === 'rejected') ? 'bad' : (status === 'canceled' ? 'warnc' : ''));
    setText($('stDist'), fmt(nav.distance_remaining, 2, 'm'));
    setText($('stEta'), isNum(nav.eta_s) ? fmtDuration(nav.eta_s) : '—');

    const p = st.pose;
    setText($('stPose'), isPose(p) ? 'x ' + p.x.toFixed(2) + '  y ' + p.y.toFixed(2) + '  ' + deg(p.yaw) + (p.frame && p.frame !== 'map' ? ' (' + p.frame + ')' : '') : '無定位');
    setCls($('stPose'), isPose(p) ? '' : 'warnc');
    const op = st.odom_pose;
    setText($('stOdom'), isPose(op) ? 'x ' + op.x.toFixed(2) + '  y ' + op.y.toFixed(2) + '  ' + deg(op.yaw) : '無資料');
    const rates = st.rates || {};
    setText($('stScanHz'), fmt(rates.scan_hz, 1, 'Hz'));
    setCls($('stScanHz'), isNum(rates.scan_hz) && rates.scan_hz > 0 ? 'good' : 'bad');
    setText($('stOdomHz'), fmt(rates.odom_hz, 1, 'Hz'));
    setCls($('stOdomHz'), isNum(rates.odom_hz) && rates.odom_hz > 0 ? 'good' : 'bad');
    if (!S.map) setText($('stMap'), rates.map_received ? '已收到' : '尚未收到');

    const vel = st.vel;
    setText($('odomV'), vel ? fmt(vel.v, 2, 'm/s') : '—');
    setText($('odomW'), vel ? fmt(vel.w, 2, 'rad/s') : '—');
    renderManualState();

    const activeNav = status === 'active' || status === 'sending';
    $('cancelNav').disabled = !activeNav;
    const chip = $('navChip');
    if (status && status !== 'idle') {
      chip.hidden = false;
      setText(chip, NAV_LABEL[status] || status);
      chip.dataset.kind = activeNav ? 'active' : status === 'succeeded' ? 'good' : status === 'canceled' ? '' : 'bad';
    } else chip.hidden = true;
  }

  // ------------------------------------------------------------------ theme colors
  let C = {};
  const probe = document.createElement('canvas').getContext('2d', { willReadFrequently: true });
  function parseColor(css) {
    probe.clearRect(0, 0, 1, 1);
    probe.fillStyle = '#000';
    probe.fillStyle = css;
    probe.fillRect(0, 0, 1, 1);
    const d = probe.getImageData(0, 0, 1, 1).data;
    return [d[0], d[1], d[2]];
  }
  function loadColors() {
    const cs = getComputedStyle(document.documentElement);
    const g = (n) => cs.getPropertyValue(n).trim();
    C = {
      bg: g('--cv-bg'), free: g('--cv-free'), occ: g('--cv-occ'), unknown: g('--cv-unknown'),
      grid: g('--cv-grid'), axis: g('--cv-axis'), laser: g('--cv-laser'), plan: g('--cv-plan'),
      robot: g('--cv-robot'), robotFill: g('--cv-robot-fill'), goal: g('--cv-goal'), wp: g('--cv-wp'),
      preview: g('--cv-preview'), text: g('--cv-text'), ring: g('--cv-ring'),
      place: g('--cv-place') || '#0ea5e9',
      font: getComputedStyle(document.body).fontFamily || 'sans-serif',
    };
    C.freeRGB = parseColor(C.free);
    C.occRGB = parseColor(C.occ);
    C.unkRGB = parseColor(C.unknown);
  }
  const darkMQ = window.matchMedia ? window.matchMedia('(prefers-color-scheme: dark)') : null;
  function onThemeChange() {
    loadColors();
    if (S.map) buildMapImage();
    markDirty();
  }
  if (darkMQ) {
    if (darkMQ.addEventListener) darkMQ.addEventListener('change', onThemeChange);
    else if (darkMQ.addListener) darkMQ.addListener(onThemeChange);
  }

  // Map -> offscreen canvas, once per map message (and on theme change).
  // ImageData row r == map row r. The world transform flips y, so row 0 ends up at the bottom.
  // Cheap enough for the ~2 s mapping updates: the canvas + ImageData are reused while the size
  // is unchanged, and each cell is one 32-bit LUT store.
  let mapLut = null, mapLutKey = '';
  function mapLut32() {
    const f = C.freeRGB, o = C.occRGB, u = C.unkRGB;
    const key = [f, o, u].join('|');
    if (mapLut && mapLutKey === key) return mapLut;
    const bytes = new Uint8Array(256 * 4);
    for (let v = 0; v < 256; v++) {
      const t = v / 100;
      const rgb = v > 100 ? u : [f[0] + (o[0] - f[0]) * t, f[1] + (o[1] - f[1]) * t, f[2] + (o[2] - f[2]) * t];
      bytes[v * 4] = rgb[0]; bytes[v * 4 + 1] = rgb[1]; bytes[v * 4 + 2] = rgb[2]; bytes[v * 4 + 3] = 255;
    }
    mapLut = new Uint32Array(bytes.buffer);   // same byte order as the ImageData view below
    mapLutKey = key;
    return mapLut;
  }
  function buildMapImage() {
    const m = S.map;
    if (!m) return;
    if (!m.canvas || m.canvas.width !== m.w || m.canvas.height !== m.h) {
      m.canvas = document.createElement('canvas');
      m.canvas.width = m.w;
      m.canvas.height = m.h;
      m.img = null;
    }
    const cx = m.canvas.getContext('2d');
    if (!m.img) m.img = cx.createImageData(m.w, m.h);
    const px = new Uint32Array(m.img.data.buffer, m.img.data.byteOffset, m.w * m.h);
    const src = m.data, lut = mapLut32();
    for (let i = 0; i < src.length; i++) px[i] = lut[src[i]];
    cx.putImageData(m.img, 0, 0);
  }

  // ------------------------------------------------------------------ view / transforms
  const canvas = $('map');
  const ctx = canvas.getContext('2d');
  const box = $('canvasBox');
  let W = 300, H = 300, DPR = 1;
  // view: world point (cx,cy) at the canvas centre, `scale` CSS px per metre.
  const V = {
    // `user` = the user has panned/zoomed; until then the view re-fits on resize.
    map: { cx: 0, cy: 0, scale: 50, init: false, user: false },
    lidar: { cx: 0, cy: 0, scale: 50, init: false, user: false },
  };
  const MIN_SCALE = 2, MAX_SCALE = 3000;

  function scanFresh() {
    return !!S.scan && performance.now() - S.scanAt < SCAN_STALE_MS;
  }
  // R4: the backend nulls `pose` when TF is stale; additionally never trust a pose from a
  // state message that is itself old (stream stalled), so no stale robot marker is drawn.
  function robotPose() {
    if (!S.state || Date.now() - S.stateRecvAt > STATE_STALE_MS) return null;
    const p = S.state.pose;
    return isPose(p) ? { x: p.x, y: p.y, yaw: isNum(p.yaw) ? p.yaw : 0 } : null;
  }
  function laserPose() {
    return scanFresh() && isPose(S.scan.laser_pose) ? S.scan.laser_pose : null;
  }
  // Lidar (robot-centric) view when chosen explicitly, or automatically when there is no map,
  // or when scans keep arriving without any pose / laser_pose (lidar-only mode, or TF stale)
  // so they cannot be placed on the map. The 2 s hold avoids flicker when TF is borderline.
  function isLidarView() {
    if (S.viewMode === 'lidar') return true;
    if (S.viewMode === 'map') return false;
    if (!S.map) return true;
    if (!scanFresh() || laserPose() || robotPose()) return false;
    return performance.now() - S.placedAt > UNPLACED_MS;
  }
  function curView() { return isLidarView() ? V.lidar : V.map; }
  function w2s(v, x, y) { return [W / 2 + (x - v.cx) * v.scale, H / 2 - (y - v.cy) * v.scale]; }
  function s2w(v, sx, sy) { return [v.cx + (sx - W / 2) / v.scale, v.cy - (sy - H / 2) / v.scale]; }

  function fitMap(fill) {
    const m = S.map;
    if (!m || W < 10 || H < 10) return;
    const b = mapBox(m);
    const mw = Math.max(b.x1 - b.x0, 0.5), mh = Math.max(b.y1 - b.y0, 0.5);
    V.map.cx = (b.x0 + b.x1) / 2;
    V.map.cy = (b.y0 + b.y1) / 2;
    V.map.scale = clamp(Math.min(W / mw, H / mh) * (fill || 0.94), MIN_SCALE, MAX_SCALE);
    V.map.init = true;
    V.map.user = false;
    S.follow = false;
    renderFollowBtn();
    markDirty();
  }
  function fitLidar() {
    V.lidar.cx = 0;
    V.lidar.cy = 0;
    V.lidar.scale = clamp(Math.min(W, H) / 2 / 4.5, MIN_SCALE, MAX_SCALE);  // ~4.5 m radius
    V.lidar.init = true;
    V.lidar.user = false;
  }
  function zoomAt(v, factor, sx, sy) {
    v.user = true;
    const before = s2w(v, sx, sy);
    v.scale = clamp(v.scale * factor, MIN_SCALE, MAX_SCALE);
    const after = s2w(v, sx, sy);
    v.cx += before[0] - after[0];
    v.cy += before[1] - after[1];
    markDirty();
  }
  function centerOnRobot() {
    if (isLidarView()) { V.lidar.cx = 0; V.lidar.cy = 0; markDirty(); return true; }
    const p = robotPose() || laserPose();
    if (!p) return false;
    V.map.cx = p.x;
    V.map.cy = p.y;
    V.map.user = true;
    markDirty();
    return true;
  }

  function resizeCanvas() {
    const r = box.getBoundingClientRect();
    const dpr = Math.min(window.devicePixelRatio || 1, 3);
    const w = Math.max(1, Math.round(r.width)), h = Math.max(1, Math.round(r.height));
    if (w === W && h === H && dpr === DPR && canvas.width === Math.round(w * dpr)) return;
    W = w; H = h; DPR = dpr;
    canvas.width = Math.round(w * dpr);
    canvas.height = Math.round(h * dpr);
    if (!V.lidar.init || !V.lidar.user) fitLidar();
    if (S.map && (!V.map.init || !V.map.user)) {
      const f = S.follow;
      fitMap();
      if (f) { S.follow = true; renderFollowBtn(); }
    }
    markDirty();
  }
  if (typeof ResizeObserver !== 'undefined') new ResizeObserver(resizeCanvas).observe(box);
  window.addEventListener('resize', resizeCanvas);

  // ------------------------------------------------------------------ render loop
  let rafPending = false;
  function markDirty() {
    if (rafPending) return;
    rafPending = true;
    requestAnimationFrame(render);
  }

  function niceStep(x) {
    const p = Math.pow(10, Math.floor(Math.log10(x)));
    const n = x / p;
    return (n <= 1 ? 1 : n <= 2 ? 2 : n <= 5 ? 5 : 10) * p;
  }
  function fmtLen(m) {
    if (m >= 1) return (Math.round(m * 10) / 10) + ' m';
    return Math.round(m * 100) + ' cm';
  }

  function render() {
    rafPending = false;
    if (canvas.width !== Math.round(W * DPR) || (window.devicePixelRatio || 1) !== DPR) resizeCanvas();
    ctx.setTransform(DPR, 0, 0, DPR, 0, 0);
    ctx.fillStyle = C.bg;
    ctx.fillRect(0, 0, W, H);
    const lidar = isLidarView();
    const v = lidar ? V.lidar : V.map;
    if (!lidar && S.follow) {
      const p = robotPose();
      if (p) { v.cx = p.x; v.cy = p.y; }
    }
    try {
      if (lidar) renderLidar(v); else renderMap(v);
      drawScaleBar(v);
    } catch (e) {
      console.error('render', e);
    }
    updateViewLabel(lidar);
  }

  function drawGrid(v) {
    const step = niceStep(70 / v.scale);
    const tl = s2w(v, 0, 0), br = s2w(v, W, H);
    ctx.lineWidth = 1;
    ctx.strokeStyle = C.grid;
    ctx.beginPath();
    for (let x = Math.ceil(tl[0] / step) * step; x <= br[0]; x += step) {
      const sx = Math.round(w2s(v, x, 0)[0]) + 0.5;
      ctx.moveTo(sx, 0); ctx.lineTo(sx, H);
    }
    for (let y = Math.ceil(br[1] / step) * step; y <= tl[1]; y += step) {
      const sy = Math.round(w2s(v, 0, y)[1]) + 0.5;
      ctx.moveTo(0, sy); ctx.lineTo(W, sy);
    }
    ctx.stroke();
  }

  function drawOriginAxes(v) {
    const o = w2s(v, 0, 0);
    const L = 28;
    ctx.lineWidth = 2;
    ctx.strokeStyle = '#e5484d';
    ctx.beginPath(); ctx.moveTo(o[0], o[1]); ctx.lineTo(o[0] + L, o[1]); ctx.stroke();
    ctx.strokeStyle = '#30a46c';
    ctx.beginPath(); ctx.moveTo(o[0], o[1]); ctx.lineTo(o[0], o[1] - L); ctx.stroke();
  }

  // saved places (places.js -> window.AGVMAP.setPlaces): pin + heading + name
  function drawPlaces(v) {
    if (!S.places || !S.places.length) return;
    ctx.save();
    ctx.font = '600 12px ' + C.font;
    ctx.textAlign = 'center';
    ctx.textBaseline = 'bottom';
    S.places.forEach((p) => {
      if (!isNum(p.x) || !isNum(p.y)) return;
      const [sx, sy] = w2s(v, p.x, p.y);
      if (sx < -50 || sy < -50 || sx > W + 50 || sy > H + 50) return;
      if (isNum(p.yaw)) drawArrow(sx, sy, p.yaw, 18, C.place, 2);
      ctx.beginPath();
      ctx.arc(sx, sy, 6, 0, Math.PI * 2);
      ctx.fillStyle = C.place;
      ctx.fill();
      ctx.lineWidth = 2;
      ctx.strokeStyle = C.bg;
      ctx.stroke();
      const tw = ctx.measureText(p.name).width;
      ctx.fillStyle = C.bg;
      ctx.globalAlpha = 0.8;
      ctx.fillRect(sx - tw / 2 - 4, sy - 26, tw + 8, 17);
      ctx.globalAlpha = 1;
      ctx.fillStyle = C.place;
      ctx.fillText(p.name, sx, sy - 10);
    });
    ctx.restore();
  }
  function renderMap(v) {
    const m = S.map;
    if (m && m.canvas) {
      ctx.save();
      // world -> screen: x' = W/2 + (x-cx)s, y' = H/2 - (y-cy)s
      ctx.transform(v.scale, 0, 0, -v.scale, W / 2 - v.cx * v.scale, H / 2 + v.cy * v.scale);
      ctx.translate(m.ox, m.oy);
      if (m.oyaw) ctx.rotate(m.oyaw);
      ctx.imageSmoothingEnabled = false;
      ctx.drawImage(m.canvas, 0, 0, m.w * m.res, m.h * m.res);
      ctx.restore();
    }
    drawGrid(v);
    drawOriginAxes(v);

    // global plan
    if (S.plan.length > 1) {
      ctx.lineWidth = 3;
      ctx.lineJoin = 'round';
      ctx.lineCap = 'round';
      ctx.strokeStyle = C.plan;
      ctx.beginPath();
      for (let i = 0; i < S.plan.length; i++) {
        const p = w2s(v, S.plan[i][0], S.plan[i][1]);
        if (i) ctx.lineTo(p[0], p[1]); else ctx.moveTo(p[0], p[1]);
      }
      ctx.stroke();
    }

    const st = S.state || {};
    const nav = st.nav || {};
    const navActive = nav.status === 'active' || nav.status === 'sending';

    // executed waypoints (while the waypoint action runs)
    if (navActive && nav.kind === 'waypoints' && S.sentWaypoints.length) {
      const idx = isNum(nav.waypoint_index) ? nav.waypoint_index : 0;
      drawWaypointList(v, S.sentWaypoints, idx, 0.55);
    }
    // waypoints being edited
    if (S.waypoints.length) drawWaypointList(v, S.waypoints, -1, 1);
    drawPlaces(v);

    // goal marker
    let goal = null;
    if (navActive && isPose(nav.goal)) goal = nav.goal;
    else if (S.pendingGoal && performance.now() - S.pendingGoal.at < 4000) goal = S.pendingGoal;
    if (goal && !(nav.kind === 'waypoints' && navActive)) drawGoal(v, goal);

    // laser points (only with a fresh laser_pose; R4 sends null when TF is stale)
    const lp = laserPose();
    if (lp) drawScan(v, lp.x, lp.y, isNum(lp.yaw) ? lp.yaw : 0);

    // robot (never from a stale pose: see robotPose / laserPose)
    const rp = robotPose();
    if (rp) drawRobot(v, rp.x, rp.y, rp.yaw, 1);
    else if (lp) drawRobot(v, lp.x, lp.y, isNum(lp.yaw) ? lp.yaw : 0, 0.5);

    drawPreview(v);
  }

  function renderLidar(v) {
    // robot-centric: laser frame, rotated so the robot's forward (+x) points up the screen.
    const o = w2s(v, 0, 0);
    const step = niceStep(80 / v.scale);
    const maxR = Math.hypot(Math.max(o[0], W - o[0]), Math.max(o[1], H - o[1])) / v.scale;
    ctx.lineWidth = 1;
    ctx.strokeStyle = C.ring;
    ctx.fillStyle = C.text;
    ctx.font = '11px ' + C.font;
    ctx.textAlign = 'left';
    ctx.textBaseline = 'bottom';
    for (let r = step, k = 0; r <= maxR && k < 200; r += step, k++) {
      ctx.beginPath();
      ctx.arc(o[0], o[1], r * v.scale, 0, Math.PI * 2);
      ctx.stroke();
      ctx.fillText(fmtLen(r), o[0] + r * v.scale * 0.7071 + 3, o[1] - r * v.scale * 0.7071 - 1);
    }
    ctx.strokeStyle = C.axis;
    ctx.beginPath();
    ctx.moveTo(o[0], 0); ctx.lineTo(o[0], H);
    ctx.moveTo(0, o[1]); ctx.lineTo(W, o[1]);
    ctx.stroke();
    ctx.textAlign = 'center';
    ctx.textBaseline = 'top';
    ctx.textBaseline = 'bottom';
    ctx.fillText('前方 (+x)', o[0] + 34, o[1] - 34);

    if (scanFresh()) {
      drawScanLocal(v);
    } else {
      ctx.font = '15px ' + C.font;
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      ctx.fillStyle = C.text;
      ctx.fillText(S.scan ? '光達資料已逾時' : '尚無光達資料 — 請啟動「' + procLabel('lidar') + '」、「' + procLabel('mapping') + '」或「' + procLabel('nav') + '」', W / 2, H / 2 + 60);
    }
    drawRobot(v, 0, 0, Math.PI / 2, 1);
  }

  function drawScanPoints(pts, n) {
    ctx.fillStyle = C.laser;
    const s = 2.6;
    for (let i = 0; i < n; i += 2) ctx.fillRect(pts[i] - s / 2, pts[i + 1] - s / 2, s, s);
  }
  const scanBuf = { arr: new Float32Array(2048) };
  function scanArr(n) {
    if (scanBuf.arr.length < n * 2) scanBuf.arr = new Float32Array(n * 2);
    return scanBuf.arr;
  }
  function drawScan(v, lx, ly, lyaw) {
    const sc = S.scan, rs = sc.ranges;
    const a0 = Number(sc.angle_min) || 0, inc = Number(sc.angle_increment) || 0;
    const pts = scanArr(rs.length);
    let n = 0;
    const c = Math.cos(lyaw), s = Math.sin(lyaw);
    for (let i = 0; i < rs.length; i++) {
      const r = rs[i];
      if (!isNum(r) || r <= 0) continue;
      const a = a0 + i * inc;
      const px = r * Math.cos(a), py = r * Math.sin(a);
      const wx = lx + c * px - s * py, wy = ly + s * px + c * py;
      pts[n++] = W / 2 + (wx - v.cx) * v.scale;
      pts[n++] = H / 2 - (wy - v.cy) * v.scale;
    }
    drawScanPoints(pts, n);
  }
  function drawScanLocal(v) {
    // laser (x,y) -> view (-y, x): +x (forward) points up
    const sc = S.scan, rs = sc.ranges;
    const a0 = Number(sc.angle_min) || 0, inc = Number(sc.angle_increment) || 0;
    const pts = scanArr(rs.length);
    let n = 0;
    for (let i = 0; i < rs.length; i++) {
      const r = rs[i];
      if (!isNum(r) || r <= 0) continue;
      const a = a0 + i * inc;
      const vx = -r * Math.sin(a), vy = r * Math.cos(a);
      pts[n++] = W / 2 + (vx - v.cx) * v.scale;
      pts[n++] = H / 2 - (vy - v.cy) * v.scale;
    }
    drawScanPoints(pts, n);
  }

  function drawArrow(sx, sy, yaw, len, color, width) {
    const ex = sx + Math.cos(yaw) * len, ey = sy - Math.sin(yaw) * len;
    const hl = Math.min(12, len * 0.45);
    ctx.strokeStyle = color;
    ctx.fillStyle = color;
    ctx.lineWidth = width || 3;
    ctx.lineCap = 'round';
    ctx.beginPath();
    ctx.moveTo(sx, sy);
    ctx.lineTo(ex - Math.cos(yaw) * hl * 0.6, ey + Math.sin(yaw) * hl * 0.6);
    ctx.stroke();
    const sa = -yaw;  // screen angle
    ctx.beginPath();
    ctx.moveTo(ex, ey);
    ctx.lineTo(ex - hl * Math.cos(sa - 0.45), ey - hl * Math.sin(sa - 0.45));
    ctx.lineTo(ex - hl * Math.cos(sa + 0.45), ey - hl * Math.sin(sa + 0.45));
    ctx.closePath();
    ctx.fill();
  }

  function drawRobot(v, x, y, yaw, alpha) {
    const p = w2s(v, x, y);
    // keep the robot visible when zoomed far out
    const k = Math.max(v.scale, 22 / 0.25);
    const L = 0.25 * k, Wd = 0.2 * k;
    ctx.save();
    ctx.globalAlpha = alpha;
    ctx.translate(p[0], p[1]);
    ctx.rotate(-yaw);
    ctx.fillStyle = C.robotFill;
    ctx.strokeStyle = C.robot;
    ctx.lineWidth = 2;
    ctx.beginPath();
    if (ctx.roundRect) ctx.roundRect(-L / 2, -Wd / 2, L, Wd, Math.min(L, Wd) * 0.15);
    else ctx.rect(-L / 2, -Wd / 2, L, Wd);
    ctx.fill();
    ctx.stroke();
    // heading
    ctx.fillStyle = C.robot;
    ctx.beginPath();
    ctx.moveTo(L / 2 + Math.max(8, L * 0.35), 0);
    ctx.lineTo(L / 2 - L * 0.12, -Wd * 0.32);
    ctx.lineTo(L / 2 - L * 0.12, Wd * 0.32);
    ctx.closePath();
    ctx.fill();
    ctx.restore();
  }

  function drawGoal(v, g) {
    const p = w2s(v, g.x, g.y);
    ctx.strokeStyle = C.goal;
    ctx.lineWidth = 2.5;
    ctx.beginPath();
    ctx.arc(p[0], p[1], 9, 0, Math.PI * 2);
    ctx.stroke();
    ctx.beginPath();
    ctx.arc(p[0], p[1], 3, 0, Math.PI * 2);
    ctx.fillStyle = C.goal;
    ctx.fill();
    drawArrow(p[0], p[1], isNum(g.yaw) ? g.yaw : 0, 30, C.goal, 3);
  }

  function drawWaypointList(v, list, activeIdx, alpha) {
    ctx.save();
    ctx.globalAlpha = alpha;
    ctx.setLineDash([6, 5]);
    ctx.lineWidth = 2;
    ctx.strokeStyle = C.wp;
    ctx.beginPath();
    list.forEach((w, i) => {
      const p = w2s(v, w.x, w.y);
      if (i) ctx.lineTo(p[0], p[1]); else ctx.moveTo(p[0], p[1]);
    });
    ctx.stroke();
    ctx.setLineDash([]);
    ctx.font = 'bold 11px ' + C.font;
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    list.forEach((w, i) => {
      const p = w2s(v, w.x, w.y);
      drawArrow(p[0], p[1], w.yaw, 26, C.wp, 2.5);
      ctx.beginPath();
      ctx.arc(p[0], p[1], i === activeIdx ? 11 : 9, 0, Math.PI * 2);
      ctx.fillStyle = i === activeIdx ? C.goal : C.wp;
      ctx.fill();
      ctx.fillStyle = '#fff';
      ctx.fillText(String(i + 1), p[0], p[1] + 0.5);
    });
    ctx.restore();
  }

  function drawPreview(v) {
    const g = gesture;
    if (!g || g.type !== 'pose') return;
    const p = w2s(v, g.wx, g.wy);
    const col = g.tool === 'initial' ? C.robot : g.tool === 'goal' ? C.goal : C.wp;
    ctx.beginPath();
    ctx.arc(p[0], p[1], 7, 0, Math.PI * 2);
    ctx.fillStyle = col;
    ctx.fill();
    const yaw = g.dragged ? g.yaw : defaultYaw(g.tool, g.wx, g.wy);
    drawArrow(p[0], p[1], yaw, g.dragged ? Math.max(40, g.dragLen) : 34, g.dragged ? C.preview : col, 4);
    ctx.font = '12px ' + C.font;
    ctx.fillStyle = C.text;
    ctx.textAlign = 'left';
    ctx.textBaseline = 'top';
    ctx.fillText(g.wx.toFixed(2) + ', ' + g.wy.toFixed(2) + '  ' + deg(yaw), p[0] + 10, p[1] + 10);
  }

  function drawScaleBar(v) {
    const len = niceStep(90 / v.scale);
    const px = len * v.scale;
    // position comes from the CSS-placed #scaleAnchor (right end of the bar = its right edge)
    let x0 = W - 16 - px, y0 = 30;
    const an = $('scaleAnchor');
    if (an) {
      const ar = an.getBoundingClientRect(), br = box.getBoundingClientRect();
      if (ar.width || ar.height) { x0 = ar.right - br.left - px; y0 = ar.bottom - br.top; }
    }
    ctx.strokeStyle = C.text;
    ctx.fillStyle = C.text;
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(x0, y0 - 6); ctx.lineTo(x0, y0); ctx.lineTo(x0 + px, y0); ctx.lineTo(x0 + px, y0 - 6);
    ctx.stroke();
    ctx.font = '12px ' + C.font;
    ctx.textAlign = 'center';
    ctx.textBaseline = 'bottom';
    ctx.fillText(fmtLen(len), x0 + px / 2, y0 - 3);
  }

  function updateViewLabel(lidar) {
    let t;
    if (lidar) {
      t = '光達視圖（以機器人為中心）';
      if (S.viewMode === 'auto') t += S.map ? ' · 無定位' : ' · 尚無地圖';
    } else {
      t = '地圖視圖';
      if (!S.map) t += ' · 尚無地圖';
      else if (mappingRunning()) t += ' · 建圖中';
      if (laserPose() && S.scan.laser_pose_frame === 'odom') t += ' · 雷射以 odom 座標顯示';
      else if (scanFresh() && !laserPose()) t += ' · 雷射無座標轉換';
      if (!robotPose()) t += ' · 無定位';
    }
    if (S.viewMode !== 'auto') t += '（手動）';
    setText($('viewLabel'), t);
    setText($('viewBtnVal'), { auto: '自動', map: '地圖', lidar: '光達' }[S.viewMode]);
  }

  // ------------------------------------------------------------------ map interaction
  const pointers = new Map();
  let gesture = null;

  function evPos(e) {
    const r = canvas.getBoundingClientRect();
    return [e.clientX - r.left, e.clientY - r.top];
  }
  function defaultYaw(tool, wx, wy) {
    if (tool === 'wp') {
      // a tapped waypoint faces along the direction of travel
      const prev = S.waypoints.length ? S.waypoints[S.waypoints.length - 1] : robotPose();
      if (prev && Math.hypot(wx - prev.x, wy - prev.y) > 0.05) return Math.atan2(wy - prev.y, wx - prev.x);
    }
    const rp = robotPose();
    return rp ? rp.yaw : 0;
  }
  function startPan(id, pos) {
    const v = curView();
    gesture = { type: 'pan', id: id, sx: pos[0], sy: pos[1], cx0: v.cx, cy0: v.cy, moved: false };
    canvas.classList.add('dragging');
  }
  function startPinch() {
    const ps = Array.from(pointers.values());
    const v = curView();
    const mid = [(ps[0][0] + ps[1][0]) / 2, (ps[0][1] + ps[1][1]) / 2];
    gesture = {
      type: 'pinch',
      d0: Math.max(10, Math.hypot(ps[0][0] - ps[1][0], ps[0][1] - ps[1][1])),
      scale0: v.scale,
      anchor: s2w(v, mid[0], mid[1]),
    };
    v.user = true;
    S.follow = false;
    renderFollowBtn();
    markDirty();
  }

  canvas.addEventListener('pointerdown', (e) => {
    if (e.pointerType === 'mouse' && e.button !== 0 && e.button !== 1 && e.button !== 2) return;
    e.preventDefault();
    try { canvas.setPointerCapture(e.pointerId); } catch (err) { /* ignore */ }
    const pos = evPos(e);
    pointers.set(e.pointerId, pos);
    if (pointers.size === 2) { startPinch(); return; }
    if (pointers.size > 2) return;
    const drawTool = S.tool !== 'pan' && (e.pointerType !== 'mouse' || e.button === 0);
    if (!drawTool) { startPan(e.pointerId, pos); return; }
    if (isLidarView()) {
      toast('光達視圖無法設定位置，請先啟動導航模式（或建圖模式）並切換到地圖視圖');
      startPan(e.pointerId, pos);
      return;
    }
    const w = s2w(V.map, pos[0], pos[1]);
    gesture = { type: 'pose', id: e.pointerId, tool: S.tool, sx: pos[0], sy: pos[1], wx: w[0], wy: w[1], yaw: 0, dragged: false, dragLen: 0 };
    markDirty();
  });

  canvas.addEventListener('pointermove', (e) => {
    const pos = evPos(e);
    if (e.pointerType === 'mouse') {
      const w = s2w(curView(), pos[0], pos[1]);
      setText($('cursorPos'), (isLidarView() ? '前 ' + w[1].toFixed(2) + '  左 ' + (-w[0]).toFixed(2) : 'x ' + w[0].toFixed(2) + '  y ' + w[1].toFixed(2)));
    }
    if (!pointers.has(e.pointerId)) return;
    pointers.set(e.pointerId, pos);
    const g = gesture;
    if (!g) return;
    const v = curView();
    if (g.type === 'pinch' && pointers.size >= 2) {
      const ps = Array.from(pointers.values());
      const d = Math.max(10, Math.hypot(ps[0][0] - ps[1][0], ps[0][1] - ps[1][1]));
      const mid = [(ps[0][0] + ps[1][0]) / 2, (ps[0][1] + ps[1][1]) / 2];
      v.scale = clamp(g.scale0 * d / g.d0, MIN_SCALE, MAX_SCALE);
      v.cx = g.anchor[0] - (mid[0] - W / 2) / v.scale;
      v.cy = g.anchor[1] + (mid[1] - H / 2) / v.scale;
      markDirty();
    } else if (g.type === 'pan' && g.id === e.pointerId) {
      const dx = pos[0] - g.sx, dy = pos[1] - g.sy;
      if (!g.moved && Math.hypot(dx, dy) > 3) {
        g.moved = true;
        v.user = true;
        if (S.follow) { S.follow = false; renderFollowBtn(); }
      }
      v.cx = g.cx0 - dx / v.scale;
      v.cy = g.cy0 + dy / v.scale;
      markDirty();
    } else if (g.type === 'pose' && g.id === e.pointerId) {
      const len = Math.hypot(pos[0] - g.sx, pos[1] - g.sy);
      if (len > 12) {
        g.dragged = true;
        g.dragLen = len;
        g.yaw = Math.atan2(-(pos[1] - g.sy), pos[0] - g.sx);
      } else if (g.dragged) {
        g.dragLen = len;
      }
      markDirty();
    }
  });

  function endPointer(e, cancelled) {
    if (!pointers.has(e.pointerId)) return;
    pointers.delete(e.pointerId);
    const g = gesture;
    if (g && g.type === 'pose' && g.id === e.pointerId) {
      gesture = null;
      if (!cancelled) commitPose(g);
      markDirty();
    } else if (g && g.type === 'pinch') {
      if (pointers.size === 1) {
        const [id, pos] = Array.from(pointers.entries())[0];
        startPan(id, pos);
      } else if (pointers.size === 0) gesture = null;
    } else if (g && g.type === 'pan' && g.id === e.pointerId) {
      gesture = null;
    }
    if (!pointers.size) {
      gesture = null;
      canvas.classList.remove('dragging');
    }
  }
  canvas.addEventListener('pointerup', (e) => endPointer(e, false));
  canvas.addEventListener('pointercancel', (e) => endPointer(e, true));
  canvas.addEventListener('lostpointercapture', (e) => endPointer(e, true));
  canvas.addEventListener('pointerleave', (e) => { if (e.pointerType === 'mouse') setText($('cursorPos'), ''); });
  canvas.addEventListener('contextmenu', (e) => e.preventDefault());
  canvas.addEventListener('wheel', (e) => {
    e.preventDefault();
    let dy = e.deltaY;
    if (e.deltaMode === 1) dy *= 16; else if (e.deltaMode === 2) dy *= 400;
    const pos = evPos(e);
    zoomAt(curView(), Math.exp(-clamp(dy, -300, 300) * 0.0018), pos[0], pos[1]);
  }, { passive: false });

  async function commitPose(g) {
    const yaw = r3(normAngle(g.dragged ? g.yaw : defaultYaw(g.tool, g.wx, g.wy)));
    const pose = { x: r3(g.wx), y: r3(g.wy), yaw: yaw };
    if (g.tool === 'wp') {
      S.waypoints.push(pose);
      updateWpBar();
      markDirty();
      return;
    }
    if (g.tool === 'initial') {
      setTool('pan');
      await api('api/initial_pose', pose, { okMsg: '已設定初始位置' });
    } else if (g.tool === 'goal') {
      setTool('pan');
      S.pendingGoal = { x: pose.x, y: pose.y, yaw: pose.yaw, at: performance.now() };
      markDirty();
      const r = await api('api/goal', pose, { okMsg: '已送出導航目標' });
      if (!r.ok) { S.pendingGoal = null; markDirty(); }
    }
  }

  // ------------------------------------------------------------------ tools / buttons
  function setTool(t) {
    S.tool = t;
    document.body.dataset.tool = t;    // CSS: drive zones only while panning (taps go to the map)
    document.querySelectorAll('.tool').forEach((b) => b.setAttribute('aria-pressed', String(b.dataset.tool === t)));
    canvas.classList.toggle('drawing', t !== 'pan');
    updateWpBar();
    updateHint();
  }
  document.querySelectorAll('.tool').forEach((b) => b.addEventListener('click', () => {
    setTool(b.dataset.tool);
    b.blur();
  }));

  function updateHint() {
    const el = $('mapHint');
    let html = '';
    if (S.tool === 'initial') html = '按下＝位置，拖曳＝方向 <button type="button" class="btn" data-act="defpose">使用預設位置</button>';
    else if (S.tool === 'goal') html = '按下＝目標位置，拖曳＝方向';
    else if (S.tool === 'wp') html = '每次按下並拖曳新增一個路徑點';
    if (el.dataset.html !== html) {
      el.dataset.html = html;
      el.innerHTML = html;
    }
    el.hidden = !html;
  }
  $('mapHint').addEventListener('click', async (e) => {
    const b = e.target.closest('[data-act="defpose"]');
    if (!b) return;
    const d = S.config && S.config.initial_pose_default;
    if (!isPose(d)) { toast('設定檔中沒有預設初始位置'); return; }
    setTool('pan');
    await api('api/initial_pose', { x: d.x, y: d.y, yaw: isNum(d.yaw) ? d.yaw : 0 }, { okMsg: '已設定為預設初始位置' });
  });

  function updateWpBar() {
    const show = S.tool === 'wp' || S.waypoints.length > 0;
    $('wpBar').hidden = !show;
    setText($('wpCount'), String(S.waypoints.length));
    $('wpUndo').disabled = !S.waypoints.length;
    $('wpClear').disabled = !S.waypoints.length;
    $('wpRun').disabled = !S.waypoints.length;
  }
  $('wpUndo').addEventListener('click', () => { S.waypoints.pop(); updateWpBar(); markDirty(); });
  $('wpClear').addEventListener('click', () => { S.waypoints = []; updateWpBar(); markDirty(); });
  $('wpRun').addEventListener('click', async () => {
    if (!S.waypoints.length) return;
    const pts = S.waypoints.slice();
    $('wpRun').disabled = true;
    const r = await api('api/waypoints', { points: pts }, { okMsg: '已送出 ' + pts.length + ' 個路徑點' });
    if (r.ok) {
      S.sentWaypoints = pts;
      S.waypoints = [];
      setTool('pan');
    }
    updateWpBar();
    markDirty();
  });
  $('cancelNav').addEventListener('click', () => api('api/cancel', {}, { okMsg: '已取消導航' }));

  $('zoomIn').addEventListener('click', () => zoomAt(curView(), 1.4, W / 2, H / 2));
  $('zoomOut').addEventListener('click', () => zoomAt(curView(), 1 / 1.4, W / 2, H / 2));
  $('centerBtn').addEventListener('click', () => { if (!centerOnRobot()) toast('尚無機器人位置'); });
  function renderFollowBtn() { $('followBtn').setAttribute('aria-pressed', String(S.follow)); }
  $('followBtn').addEventListener('click', () => {
    S.follow = !S.follow;
    if (S.follow) V.map.user = true;
    renderFollowBtn();
    if (S.follow && !robotPose() && !isLidarView()) toast('尚無機器人位置，取得定位後會自動跟隨', 'ok');
    markDirty();
  });
  $('fitBtn').addEventListener('click', () => {
    if (isLidarView()) { fitLidar(); markDirty(); } else if (S.map) fitMap(); else toast('尚無地圖');
  });
  $('viewBtn').addEventListener('click', () => {
    S.viewMode = { auto: 'map', map: 'lidar', lidar: 'auto' }[S.viewMode];
    markDirty();
  });

  // ------------------------------------------------------------------ manual drive
  //
  // R1 (E-STOP latch): every /api/cmd_vel carries {seq, client_id, epoch}. After an E-STOP (ours,
  // or another client's: a 409 / an estop_epoch change while driving) the panel is *latched*:
  // all drive input is dropped until every drive key and the joystick are released; auto-repeat
  // keydowns (e.repeat) never start driving. Only a fresh press afterwards drives, with the new epoch.
  const joyEl = $('joy'), knob = $('joyKnob');
  const isInt = (v) => typeof v === 'number' && Number.isInteger(v);
  function makeClientId() {
    // crypto.randomUUID needs a secure context; the robot is served over plain http on the LAN.
    try {
      const a = new Uint8Array(12);
      crypto.getRandomValues(a);
      return 'web-' + Array.from(a, (b) => b.toString(16).padStart(2, '0')).join('');
    } catch (e) {
      return 'web-' + Date.now().toString(36) + '-' + Math.random().toString(36).slice(2, 12);
    }
  }
  const CLIENT_ID = makeClientId();
  let cmdSeq = 0;           // strictly increasing per page load
  const drive = {
    joyId: null, jx: 0, jy: 0,
    thrId: null, thr: 0,    // two-thumb controls: throttle slider (-1 back .. 1 forward)
    strId: null, str: 0,    //                     steering slider (-1 right .. 1 left)
    rampV: 0, rampAt: 0,    // speed actually commanded while ramping up (see rampSpeed)
    sentAt: 0, lastSteer: 0,
    keys: new Set(),        // drive keys physically held (fresh presses only)
    timer: null, inflight: false, inflightAt: 0, lastCmd: { v: 0, w: 0 },
    latched: false, latchMsg: '',
    session: 0,             // bumped on every latch: replies from older sessions are ignored
    epoch: 0,               // estop_epoch captured when the current drive activation started
  };

  function adoptEpoch(e) {
    if (!isInt(e)) return;
    const prev = S.epoch;
    S.epoch = e;
    if (prev !== e) setText($('stEpoch'), String(e));
    // someone (any client) pressed E-STOP while we were driving: latch locally right away
    if (prev !== null && prev !== e && driveActive()) latch('已緊急停止：放開後再操作');
  }
  function refreshEpoch() {
    fetch('api/config', { cache: 'no-store' })
      .then((r) => r.json())
      .then((d) => { if (d && isInt(d.estop_epoch)) adoptEpoch(d.estop_epoch); })
      .catch(() => { /* SSE state carries it too */ });
  }

  // Steering = front-wheel angle, like a car: a stick position gives the same wheel angle at any
  // speed (and left is left also when reversing). /cmd_vel.angular.z is the body yaw rate, so
  // send w = v*tan(angle)/L; agv_base.py inverts it with the same |v| floor (v_min) and gets
  // the angle back (it also applies the measured steering gain).
  function steerToW(v, s) {
    const g = S.steer;
    const ang = clamp(s, -1, 1) * g.max_angle;
    const ve = v < 0 ? -Math.max(-v, g.v_min) : Math.max(v, g.v_min);
    return clamp(ve * Math.tan(ang) / g.wheelbase, -S.limits.manual_w, S.limits.manual_w);
  }
  const deadzone = (a, dz) => (Math.abs(a) < dz ? 0 : Math.sign(a) * (Math.abs(a) - dz) / (1 - dz));
  const expo = (a, e) => Math.sign(a) * Math.pow(Math.abs(a), e);
  // Response curves (shared by the knob labels): throttle expo for fine low-speed control,
  // mild steering expo for fine corrections around straight; both still reach 100 %.
  // THROTTLE_MIN: first speed past the dead zone (the motors barely move below it)
  const THROTTLE_MIN = 0.08;  // fraction of manual_v (0.04 m/s at 0.5)
  const throttleCurve = (a) => {
    const x = deadzone(a, 0.06);
    return x === 0 ? 0 : Math.sign(x) * (THROTTLE_MIN + (1 - THROTTLE_MIN) * Math.pow(Math.abs(x), 1.25));
  };
  const steerCurve = (a) => expo(deadzone(a, 0.04), 1.0);   // linear: as much angle as you drag
  // Target from the held inputs: { v: speed m/s, s: steering -1 (right) .. 1 (left) }.
  function cmdNow() {
    if (drive.latched) return { v: 0, s: 0 };
    const lv = S.limits.manual_v;
    if (drive.joyId !== null) {
      // up = forward (+v); left = front wheels left
      return { v: r3(clamp(-deadzone(drive.jy, 0.1), -1, 1) * lv), s: steerCurve(-drive.jx) };
    }
    if (drive.thrId !== null || drive.strId !== null) {
      return { v: r3(throttleCurve(drive.thr) * lv), s: steerCurve(drive.str) };
    }
    const k = drive.keys;
    const f = (k.has('up') ? 1 : 0) - (k.has('down') ? 1 : 0);
    const t = (k.has('left') ? 1 : 0) - (k.has('right') ? 1 : 0);
    return { v: r3(f * lv), s: t };
  }
  // Speed-up ramp: speeding up is limited to RAMP_ACCEL; slowing down is immediate and a
  // direction change passes through 0 first. Releasing the controls stops at once (sendZero).
  // Kept light on purpose: the base board already ramps its motors (~0.3-0.5 s to target,
  // measured 2026-11-16), a second slow ramp here made the car feel sluggish.
  const RAMP_ACCEL = 4.0;   // m/s^2  (0 -> 0.5 m/s in ~0.12 s)
  function rampSpeed(target) {
    const now = performance.now();
    const dt = drive.rampAt ? Math.min(0.2, (now - drive.rampAt) / 1000) : 0.05;
    drive.rampAt = now;
    const cur = drive.rampV;
    let out = target;
    if (cur !== 0 && target !== 0 && Math.sign(cur) !== Math.sign(target)) out = 0;
    else if (Math.abs(target) > Math.abs(cur)) {
      out = cur + Math.sign(target) * Math.min(Math.abs(target) - Math.abs(cur), RAMP_ACCEL * dt);
    }
    drive.rampV = out;
    return r3(out);
  }
  function resetRamp() { drive.rampV = 0; drive.rampAt = 0; }
  // ---- drive gate: the server (safety.py) says whether driving makes sense right now
  // (mode running, base board connected and answering, no base-board fault).
  function driveBlock() {
    if (S.connState !== 'open') return '未連線到伺服器';
    const dr = S.state && S.state.drive;
    if (!dr) return '';                    // older backend without the field: allow
    return dr.ready ? '' : (dr.reason || '尚未就緒');
  }
  let blockToastAt = 0;
  function refuseDrive() {                 // true = input refused (with a toast saying why)
    const r = driveBlock();
    if (!r) return false;
    if (Date.now() - blockToastAt > 1500) { toast('無法駕駛：' + r); blockToastAt = Date.now(); }
    return true;
  }
  function renderDriveBlock() {
    const r = driveBlock();
    document.body.dataset.drive = r ? 'blocked' : 'ready';
    const el = $('driveBlock');
    if (el) { setText($('driveBlockText'), r); el.hidden = !r; }
    if (r && inputHeld() && !drive.latched) {
      toast('已停止駕駛：' + r, 'error');
      releaseAll();                        // e.g. the base board vanished while driving
    }
  }
  function inputHeld() {
    return drive.joyId !== null || drive.thrId !== null || drive.strId !== null || drive.keys.size > 0;
  }
  function driveActive() { return !drive.latched && inputHeld(); }

  function postCmd(c, active) {
    const session = drive.session;
    const body = {
      v: c.v, w: c.w, seq: ++cmdSeq, client_id: CLIENT_ID,
      epoch: active ? drive.epoch : (S.epoch == null ? 0 : S.epoch),
    };
    if (active) { drive.inflight = true; drive.inflightAt = Date.now(); }
    const t0 = performance.now();
    return api('api/cmd_vel', body, { quiet: true, timeout: 2000 }).then((r) => {
      if (r.ok) {
        const rtt = performance.now() - t0;
        drive.rtt = drive.rtt == null ? rtt : drive.rtt * 0.8 + rtt * 0.2;
        const el = $('stRtt');
        setText(el, Math.round(drive.rtt) + ' ms');
        setCls(el, drive.rtt < 80 ? 'good' : drive.rtt < 200 ? 'warnc' : 'bad');
      }
      const current = active && session === drive.session;
      if (current) drive.inflight = false;
      if (r.ok) return r;                           // includes {ignored:true} for out-of-order seq
      if (r.status === 409) {
        const d = r.data || {};
        if (isInt(d.estop_epoch)) adoptEpoch(d.estop_epoch); else refreshEpoch();
        // latch only for the live activation (a late 409 from before the release is moot)
        if (current && driveActive()) latch(r.message || '已緊急停止：放開後再操作');
        return r;
      }
      if (current && driveActive()) toast(r.message);
      return r;
    });
  }
  function sendCmd() {
    if (!driveActive()) return;
    const t = cmdNow();
    const v = rampSpeed(t.v);
    const c = { v: v, w: r3(steerToW(v, t.s)) };
    drive.lastCmd = c;
    drive.lastSteer = t.s;
    renderCmd();
    // don't pile up requests on a slow link; the backend deadman covers short gaps
    if (drive.inflight && Date.now() - drive.inflightAt < 1000) return;
    drive.sentAt = Date.now();
    postCmd(c, true);
  }
  // Called on every finger / mouse move: send right away instead of waiting for the 100 ms
  // heartbeat (at most every 50 ms).
  function sendSoon() {
    if (driveActive() && drive.timer && Date.now() - drive.sentAt >= 50) sendCmd();
  }
  function sendZero() {
    resetRamp();
    drive.lastSteer = 0;
    drive.lastCmd = { v: 0, w: 0 };
    renderCmd();
    postCmd({ v: 0, w: 0 }, false);
  }
  function stopTimer() {
    if (drive.timer) { clearInterval(drive.timer); drive.timer = null; }
    drive.inflight = false;
  }
  function driveUpdate() {
    if (driveActive()) {
      if (!drive.timer) {
        drive.epoch = S.epoch == null ? 0 : S.epoch;   // a fresh press uses the newest epoch
        resetRamp();
        sendCmd();
        drive.timer = setInterval(sendCmd, 100);
      }
    } else if (drive.timer) {
      stopTimer();
      sendZero();
    }
    checkUnlatch();
  }
  function latch(msg) {
    drive.session++;
    drive.latched = true;
    drive.latchMsg = msg || '已緊急停止';
    stopTimer();                 // no zero here: the E-STOP routine already published zeros
    resetRamp();
    drive.lastSteer = 0;
    drive.lastCmd = { v: 0, w: 0 };
    drive.jx = 0;
    drive.jy = 0;
    drive.thr = 0;
    drive.str = 0;
    setKnob();
    placeSliders();
    renderCmd();
    checkUnlatch();              // nothing held -> free immediately
    renderLatch();
  }
  function checkUnlatch() {
    if (drive.latched && !inputHeld()) {
      drive.latched = false;
      renderLatch();
    }
  }
  function renderLatch() {
    joyEl.classList.toggle('latched', drive.latched);
    document.querySelectorAll('.slider').forEach((el) => el.classList.toggle('latched', drive.latched));
    renderManualState();
    renderStopBanner();
  }
  function renderManualState() {
    const el = $('manualState');
    if (drive.latched) {
      setText(el, '已停止（請放開）');
      setCls(el, 'bad');
      return;
    }
    const man = S.state && S.state.manual;
    setText(el, man ? (man.active ? '控制中' : '待命') : '—');
    setCls(el, man && man.active ? 'good' : '');
  }
  function steerText(s) {
    const deg = Math.round(Math.abs(s) * S.steer.max_angle * 180 / Math.PI);
    return deg === 0 ? '直行' : (s > 0 ? '左 ' : '右 ') + deg + '°';
  }
  function renderCmd() {
    setText($('cmdV'), drive.lastCmd.v.toFixed(2) + ' m/s');
    setText($('cmdW'), steerText(drive.lastSteer));
  }
  function setKnob() {
    const r = joyEl.clientWidth / 2 - 29;
    knob.style.transform = 'translate(' + (drive.jx * r).toFixed(1) + 'px,' + (drive.jy * r).toFixed(1) + 'px)';
  }
  function joyFromEvent(e) {
    if (drive.latched) return;   // latched: the knob stays centred, nothing is commanded
    const rect = joyEl.getBoundingClientRect();
    const r = Math.max(10, rect.width / 2 - 29);
    let dx = (e.clientX - (rect.left + rect.width / 2)) / r;
    let dy = (e.clientY - (rect.top + rect.height / 2)) / r;
    const m = Math.hypot(dx, dy);
    if (m > 1) { dx /= m; dy /= m; }
    drive.jx = dx;
    drive.jy = dy;
    setKnob();
  }
  function releaseJoy() {
    if (drive.joyId === null) return;
    const id = drive.joyId;
    drive.joyId = null;
    drive.jx = 0;
    drive.jy = 0;
    joyEl.classList.remove('active');
    try { if (joyEl.hasPointerCapture && joyEl.hasPointerCapture(id)) joyEl.releasePointerCapture(id); } catch (err) { /* ignore */ }
    setKnob();
    driveUpdate();
  }
  joyEl.addEventListener('pointerdown', (e) => {
    if (drive.joyId !== null) return;
    if (e.pointerType === 'mouse' && e.button !== 0) return;
    e.preventDefault();
    if (refuseDrive()) return;
    try { joyEl.setPointerCapture(e.pointerId); } catch (err) { /* ignore */ }
    drive.joyId = e.pointerId;           // tracked even when latched, to know when it is released
    joyEl.classList.add('active');
    joyFromEvent(e);
    driveUpdate();
  });
  joyEl.addEventListener('pointermove', (e) => {
    if (e.pointerId !== drive.joyId) return;
    joyFromEvent(e);
    sendSoon();
  });
  const onJoyEnd = (e) => { if (e.pointerId === drive.joyId) releaseJoy(); };
  ['pointerup', 'pointercancel', 'lostpointercapture'].forEach((t) => joyEl.addEventListener(t, onJoyEnd));
  // the capture can be lost silently (element re-layout, browser quirks): the window always hears it
  window.addEventListener('pointerup', onJoyEnd, true);
  window.addEventListener('pointercancel', onJoyEnd, true);
  joyEl.addEventListener('contextmenu', (e) => e.preventDefault());

  // ------------------------------------------------------------------ two-thumb controls
  // Left thumb: throttle (vertical), right thumb: steering (horizontal). Both spring back to 0
  // on release and are relative: the value is the drag distance from where the finger landed,
  // so touching the end of the track never jumps to full speed / full lock.
  const sliders = [];
  function placeSliders() { sliders.forEach((sl) => sl.place()); }
  const buzz = (ms) => { try { if (navigator.vibrate) navigator.vibrate(ms); } catch (e) { /* ignore */ } };
  // zone (optional): a larger touch area. Pressing inside it moves the whole slider so its
  // centre is under the finger (floating stick, landscape); on release it slides back home.
  // The slider itself also accepts touches (portrait / zones hidden by CSS).
  function makeSlider(el, knobEl, axis, idKey, valKey, label, zone) {
    let origin = 0;
    let holder = null;               // element that owns the pointer capture
    const fill = el.querySelector('.sl-fill');
    const travel = () => {
      const r = el.getBoundingClientRect();
      return Math.max(10, (axis === 'y' ? r.height : r.width) / 2 - 29);
    };
    const coord = (e) => (axis === 'y' ? e.clientY : e.clientX);
    function place() {
      const val = drive[valKey];
      const tr = travel();
      const off = -val * tr;
      knobEl.style.transform = axis === 'y' ? 'translateY(' + off.toFixed(1) + 'px)' : 'translateX(' + off.toFixed(1) + 'px)';
      const txt = drive[idKey] !== null ? label(val) : '';
      if (knobEl.textContent !== txt) knobEl.textContent = txt;
      if (fill) {      // bar from the centre to the knob: how much is applied
        const len = Math.abs(off);
        const r = el.getBoundingClientRect();
        const mid = (axis === 'y' ? r.height : r.width) / 2;
        const startPx = (off < 0 ? mid + off : mid).toFixed(1) + 'px';
        if (axis === 'y') { fill.style.top = startPx; fill.style.height = len.toFixed(1) + 'px'; }
        else { fill.style.left = startPx; fill.style.width = len.toFixed(1) + 'px'; }
        el.dataset.dir = val > 0.02 ? 'pos' : val < -0.02 ? 'neg' : '';
      }
    }
    function floatTo(e) {            // centre the slider on the finger
      el.style.transition = 'none';
      el.style.translate = '0px 0px';
      const r = el.getBoundingClientRect();
      const dx = e.clientX - (r.left + r.width / 2), dy = e.clientY - (r.top + r.height / 2);
      el.style.translate = dx.toFixed(1) + 'px ' + dy.toFixed(1) + 'px';
      void el.offsetWidth;           // apply without animation, then re-enable it for going home
      el.style.transition = '';
      el.classList.add('floating');
    }
    function goHome() {
      if (!el.classList.contains('floating')) return;
      el.classList.remove('floating');
      el.style.translate = '0px 0px';
    }
    let lastSign = 0;
    function fromEvent(e) {
      if (drive.latched) return;   // latched: stays centred, nothing is commanded
      drive[valKey] = clamp(-(coord(e) - origin) / travel(), -1, 1);
      const sg = Math.sign(Math.round(drive[valKey] * 20));
      if (sg !== lastSign) { if (lastSign !== 0 || sg !== 0) buzz(6); lastSign = sg; }   // tick when crossing centre
      place();
    }
    function release() {
      if (drive[idKey] === null) return;
      const id = drive[idKey];
      drive[idKey] = null;
      drive[valKey] = 0;
      el.classList.remove('active');
      try { if (holder && holder.hasPointerCapture && holder.hasPointerCapture(id)) holder.releasePointerCapture(id); } catch (err) { /* ignore */ }
      holder = null;
      place();
      goHome();
      driveUpdate();
    }
    function onDown(e) {
      if (drive[idKey] !== null) {
        // A finger we still think is down but whose capture is gone (its pointerup/cancel was
        // swallowed, e.g. by an iOS system gesture) would block this control forever: drop it.
        const stale = !holder || !holder.hasPointerCapture || !holder.hasPointerCapture(drive[idKey]);
        if (!stale || e.pointerId === drive[idKey]) return;
        release();
      }
      if (e.pointerType === 'mouse' && e.button !== 0) return;
      e.preventDefault();
      if (refuseDrive()) return;
      holder = e.currentTarget;
      try { holder.setPointerCapture(e.pointerId); } catch (err) { /* ignore */ }
      drive[idKey] = e.pointerId;    // tracked even when latched, to know when it is released
      origin = coord(e);
      lastSign = 0;
      if (holder === zone) floatTo(e);
      el.classList.add('active');
      buzz(10);
      fromEvent(e);
      driveUpdate();
    }
    const onMove = (e) => {
      if (e.pointerId !== drive[idKey]) return;
      fromEvent(e);
      sendSoon();
    };
    const onEnd = (e) => { if (e.pointerId === drive[idKey]) release(); };
    [el, zone].forEach((t) => {
      if (!t) return;
      t.addEventListener('pointerdown', onDown);
      t.addEventListener('pointermove', onMove);
      ['pointerup', 'pointercancel', 'lostpointercapture'].forEach((ev) => t.addEventListener(ev, onEnd));
      t.addEventListener('contextmenu', (e) => e.preventDefault());
    });
    window.addEventListener('pointerup', onEnd, true);
    window.addEventListener('pointercancel', onEnd, true);
    const sl = { place: place, release: release };
    sliders.push(sl);
    return sl;
  }
  makeSlider($('thr'), $('thrKnob'), 'y', 'thrId', 'thr',
    (a) => { const v = throttleCurve(a) * S.limits.manual_v; return Math.abs(v) < 0.005 ? '0' : Math.abs(v).toFixed(2); },
    $('zoneL'));
  makeSlider($('str'), $('strKnob'), 'x', 'strId', 'str',
    (a) => { const d = Math.round(Math.abs(steerCurve(a)) * S.steer.max_angle * 180 / Math.PI); return d + '°'; },
    $('zoneR'));
  window.addEventListener('resize', placeSliders);

  const KEYMAP = {
    KeyW: 'up', ArrowUp: 'up', KeyS: 'down', ArrowDown: 'down',
    KeyA: 'left', ArrowLeft: 'left', KeyD: 'right', ArrowRight: 'right',
  };
  // Only text-like fields swallow Space / WASD; checkboxes, selects, buttons don't.
  const TEXT_INPUT_TYPES = ['text', 'search', 'email', 'url', 'tel', 'password', 'number',
    'date', 'datetime-local', 'month', 'time', 'week'];
  function typingTarget(t) {
    if (!t || !t.tagName) return false;
    if (t.isContentEditable || t.tagName === 'TEXTAREA') return true;
    if (t.tagName === 'INPUT') return TEXT_INPUT_TYPES.indexOf(String(t.type || 'text').toLowerCase()) >= 0;
    return false;
  }
  window.addEventListener('keydown', (e) => {
    if (e.isComposing || typingTarget(e.target) || e.ctrlKey || e.metaKey || e.altKey) return;
    if (e.code === 'Space' || e.key === ' ') {
      e.preventDefault();
      if (!e.repeat) estop();
      return;
    }
    const k = KEYMAP[e.code];
    if (!k) return;
    e.preventDefault();          // also keeps arrows from scrolling / changing a focused <select>
    if (e.repeat) return;        // auto-repeat never (re)starts driving
    if (!drive.keys.has(k) && !drive.keys.size && refuseDrive()) return;
    if (!drive.keys.has(k)) {
      drive.keys.add(k);         // recorded even when latched, so we know when it is released
      driveUpdate();
    }
  }, true);
  window.addEventListener('keyup', (e) => {
    if (e.code === 'Space' || e.key === ' ') {
      if (!typingTarget(e.target)) e.preventDefault();   // keep Space from also "clicking" a focused button / checkbox
      return;
    }
    const k = KEYMAP[e.code];
    if (k && drive.keys.delete(k)) driveUpdate();
  }, true);
  function releaseAll() {
    drive.keys.clear();
    releaseJoy();
    sliders.forEach((sl) => sl.release());
    driveUpdate();
  }
  // keyups are lost while the window is unfocused: forget held keys. Any key still physically
  // held only produces e.repeat keydowns afterwards, which are ignored (R1).
  window.addEventListener('blur', releaseAll);
  document.addEventListener('visibilitychange', () => {
    if (document.hidden) releaseAll();
    else if (!es && S.connState === 'retry') { retry = 0; connect(); }
  });
  window.addEventListener('pagehide', releaseAll);

  // ------------------------------------------------------------------ E-STOP
  // R2: POST /api/stop every 300 ms (each try times out after 1 s, a few may overlap) for up to
  // 5 s until one returns ok. If none does, show "緊急停止未確認" until a later stop succeeds.
  const ESTOP_PERIOD_MS = 300, ESTOP_TRY_MS = 1000, ESTOP_WINDOW_MS = 5000, ESTOP_MAX_PARALLEL = 3;
  const ES = { status: 'idle', deadline: 0, timer: null, ctrls: new Set(), lastErr: '', okAt: 0, okMsg: '', tries: 0, startAt: 0 };
  let okBannerTimer = null;

  function estop() {
    latch('已緊急停止：放開所有按鍵與搖桿後才能再操作');
    const b = $('estop');
    b.classList.add('flash');
    setTimeout(() => b.classList.remove('flash'), 300);
    if (ES.status === 'sending') {               // already retrying: just extend the window
      ES.deadline = Date.now() + ESTOP_WINDOW_MS;
      return;
    }
    if (ES.status === 'ok' && Date.now() - ES.okAt < 300) return;   // pointerdown + click of one press
    ES.status = 'sending';
    ES.startAt = Date.now();
    ES.deadline = ES.startAt + ESTOP_WINDOW_MS;
    ES.tries = 0;
    ES.lastErr = '';
    renderStopBanner();
    estopTry();
    ES.timer = setInterval(estopTick, ESTOP_PERIOD_MS);
  }
  function estopTick() {
    if (ES.status !== 'sending') return;
    if (Date.now() >= ES.deadline) {
      clearInterval(ES.timer);
      ES.timer = null;
      if (!ES.ctrls.size) estopFailed();
      return;
    }
    if (ES.ctrls.size < ESTOP_MAX_PARALLEL) estopTry();
  }
  function estopTry() {
    ES.tries++;
    if (ES.tries > 1) renderStopBanner();
    let mine = null;
    api('api/stop', {}, {
      quiet: true, timeout: ESTOP_TRY_MS, keepalive: true,
      track: (c) => { mine = c; ES.ctrls.add(c); },
    }).then((r) => {
      if (mine) ES.ctrls.delete(mine);
      if (ES.status !== 'sending') return;
      if (r.ok) { estopOk(r.data || {}); return; }
      ES.lastErr = r.message || '未知錯誤';
      renderStopBanner();
      if (!ES.timer && !ES.ctrls.size) estopFailed();   // window over and nothing left in flight
    });
  }
  function estopOk(d) {
    ES.status = 'ok';
    ES.okAt = Date.now();
    if (ES.timer) { clearInterval(ES.timer); ES.timer = null; }
    ES.ctrls.forEach((c) => { try { c.abort(); } catch (e) { /* ignore */ } });
    ES.ctrls.clear();
    if (isInt(d.estop_epoch)) {
      // the stop response is the newest truth: adopt even if it is not larger (server restart)
      S.epoch = d.estop_epoch;
      setText($('stEpoch'), String(d.estop_epoch));
    } else refreshEpoch();
    const msg = d.message && d.message !== 'ok' ? String(d.message) : '已緊急停止';
    ES.okMsg = msg;
    toast(ES.tries > 1 ? msg + '（第 ' + ES.tries + ' 次嘗試）' : msg, 'ok');
    renderStopBanner();
    clearTimeout(okBannerTimer);
    okBannerTimer = setTimeout(renderStopBanner, 3100);
  }
  function estopFailed() {
    if (ES.status !== 'sending') return;
    ES.status = 'failed';
    if (ES.timer) { clearInterval(ES.timer); ES.timer = null; }
    toast('緊急停止未確認：' + (ES.lastErr || '伺服器沒有回應'), 'error');
    renderStopBanner();
  }

  function renderStopBanner() {
    const el = $('stopBanner');
    const txt = $('stopBannerText');
    const retryBtn = $('stopRetry');
    let kind = '', t = '';
    if (ES.status === 'failed') {
      kind = 'bad';
      t = '緊急停止未確認 — 伺服器沒有回應（' + (ES.lastErr || '逾時') + '）。請再按「緊急停止」並確認機器人已停下。';
    } else if (ES.status === 'sending') {
      kind = 'warn';
      t = '緊急停止傳送中…' + (ES.tries > 1 ? '（重試第 ' + ES.tries + ' 次）' : '');
    } else if (drive.latched) {
      kind = 'warn';
      t = drive.latchMsg || '已停止：放開所有按鍵與搖桿後才能再操作';
    } else if (ES.status === 'ok' && Date.now() - ES.okAt < 3000) {
      kind = 'ok';
      t = ES.okMsg || '已緊急停止';
    }
    el.hidden = !kind;
    el.dataset.kind = kind;
    setText(txt, t);
    retryBtn.hidden = ES.status !== 'failed';
    $('estop').classList.toggle('unconfirmed', ES.status === 'failed');
  }
  $('stopRetry').addEventListener('click', estop);

  $('estop').addEventListener('pointerdown', (e) => { if (e.button === 0 || e.pointerType !== 'mouse') estop(); });
  $('estop').addEventListener('click', estop);   // keyboard activation (Enter)

  // for places.js
  window.AGVMAP = { setPlaces: (list) => { S.places = Array.isArray(list) ? list : []; markDirty(); } };

  // ------------------------------------------------------------------ boot
  loadColors();
  resizeCanvas();
  fitLidar();
  setTool('pan');
  renderFollowBtn();
  renderCmd();
  buildProcRows();
  updateStatus();
  updateProcs();
  renderStopBanner();
  setText($('limitsText'), S.limits.manual_v.toFixed(2) + ' m/s · ' + S.limits.manual_w.toFixed(2) + ' rad/s');
  renderMapList();
  updateMapSave();
  loadConfig();
  loadMaps();
  connect();
  markDirty();
})();
