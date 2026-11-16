/* Dashboard, alerts and settings for the AGV panel.
   Fed by the 'agv:state' / 'agv:config' events app.js dispatches for every SSE message; talks
   to the server only for the settings and the hardware rescan. Never sends drive commands. */
(function () {
  'use strict';
  const $ = (id) => document.getElementById(id);
  const isNum = (v) => typeof v === 'number' && isFinite(v);
  function setText(el, t) { if (el && el.textContent !== t) el.textContent = t; }
  function setMeter(id, frac, level) {
    const el = $(id);
    if (!el) return;
    el.style.width = (isNum(frac) ? Math.max(0, Math.min(1, frac)) * 100 : 0).toFixed(1) + '%';
    el.dataset.level = level || '';
  }
  function fmtDist(m) {
    if (!isNum(m)) return '—';
    return m >= 1000 ? (m / 1000).toFixed(2) + ' km' : m.toFixed(m < 10 ? 2 : 1) + ' m';
  }
  function fmtDur(s) {
    if (!isNum(s)) return '—';
    s = Math.round(s);
    const h = Math.floor(s / 3600), m = Math.floor(s % 3600 / 60), sec = s % 60;
    if (h) return h + ' 時 ' + m + ' 分';
    if (m) return m + ' 分 ' + sec + ' 秒';
    return sec + ' 秒';
  }
  const fmtBytes = (b) => (isNum(b) ? (b >= 1024 ** 3 ? (b / 1024 ** 3).toFixed(1) + ' GB' : (b / 1024 ** 2).toFixed(0) + ' MB') : '—');
  function toast(msg, kind) {
    const box = $('toasts');
    const el = document.createElement('div');
    el.className = 'toast ' + (kind || '');
    el.textContent = msg;
    box.appendChild(el);
    setTimeout(() => { el.classList.add('out'); setTimeout(() => el.remove(), 400); }, 3000);
  }
  async function post(url, body) {
    try {
      const r = await fetch(url, { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body || {}) });
      const d = await r.json().catch(() => ({}));
      return { ok: r.ok && d.ok !== false, message: d.message || (r.ok ? '' : 'HTTP ' + r.status), data: d };
    } catch (e) {
      return { ok: false, message: '連線失敗' };
    }
  }
  const openDash = () => { if (window.AGVUI) window.AGVUI.openDrawer('dash'); };

  // ------------------------------------------------------------------ alerts
  const LEVEL_ICON = { error: '⛔', warn: '⚠️', info: 'ℹ️' };
  let alertKey = '';
  function renderAlerts(alerts) {
    alerts = Array.isArray(alerts) ? alerts : [];
    const serious = alerts.filter((a) => a.level === 'error' || a.level === 'warn');
    const top = alerts.find((a) => a.level === 'error') || null;

    const chip = $('alertChip');
    chip.hidden = !serious.length;
    chip.dataset.level = serious.some((a) => a.level === 'error') ? 'error' : 'warn';
    setText($('alertCount'), String(serious.length));

    const banner = $('alertBanner');
    banner.hidden = !top;
    banner.dataset.level = top ? top.level : '';
    setText(banner, top ? '⛔ ' + top.title + (serious.length > 1 ? '（共 ' + serious.length + ' 項，點此查看）' : '（點此查看）') : '');

    const viewing = window.AGVUI && window.AGVUI.drawerVisible() && window.AGVUI.curTab() === 'dash';
    const badge = $('dashBadge');
    badge.hidden = viewing || !serious.length;
    badge.className = 'tab-badge' + (top ? ' error' : '');

    const key = alerts.map((a) => a.id + a.level + a.title + a.detail).join('|');
    if (key === alertKey) return;
    alertKey = key;
    setText($('alertSummary'), alerts.length ? alerts.length + ' 項' : '');
    const list = $('alertList');
    list.textContent = '';
    if (!alerts.length) {
      const ok = document.createElement('div');
      ok.className = 'all-ok';
      ok.textContent = '✓ 一切正常';
      list.appendChild(ok);
      return;
    }
    alerts.forEach((a) => {
      const row = document.createElement('div');
      row.className = 'alert-item';
      row.dataset.level = a.level;
      const t = document.createElement('div');
      t.className = 'alert-title';
      t.textContent = (LEVEL_ICON[a.level] || '') + ' ' + a.title;
      row.appendChild(t);
      if (a.detail) {
        const d = document.createElement('div');
        d.className = 'alert-detail';
        d.textContent = a.detail;
        row.appendChild(d);
      }
      list.appendChild(row);
    });
  }
  $('alertChip').addEventListener('click', openDash);
  $('alertBanner').addEventListener('click', openDash);

  // ------------------------------------------------------------------ vehicle
  function renderVehicle(st) {
    const dr = st.drive || {};
    setText($('dashMode'), dr.mode_label ? dr.mode_label + (dr.ready ? ' · 可駕駛' : ' · ' + dr.reason) : '未啟動模式');
    const vel = st.vel;
    setText($('dVel'), vel && isNum(vel.v) ? vel.v.toFixed(2) : '—');
    setText($('dYawRate'), vel && isNum(vel.w) ? vel.w.toFixed(2) : '—');
    setText($('dSteer'), ($('cmdW') && $('cmdW').textContent) || '—');
    const p = st.pose || st.odom_pose;
    setText($('dHeading'), p && isNum(p.yaw) ? Math.round(p.yaw * 180 / Math.PI) + '°' : '—');
    const s = st.stats || {};
    setText($('dTrip'), fmtDist(s.trip_m));
    setText($('dTripTime'), fmtDur(s.trip_moving_s));
    setText($('dTotal'), fmtDist(s.total_m));
    setText($('dTotalTime'), fmtDur(s.total_moving_s));
  }

  // ------------------------------------------------------------------ hardware
  const ROLE_LABEL = { lidar: '光達', base: '下控板' };
  let devKey = '';
  function hwRow(id, role, hz, alerts) {
    const row = $(id);
    const r = (role || {});
    const bad = alerts.find((a) => a.id.indexOf(id === 'hwBase' ? 'base' : 'lidar') === 0);
    row.dataset.level = bad ? bad.level : (r.dev ? 'ok' : '');
    setText(row.querySelector('.hw-dev'), r.dev || '未連接');
    setText(row.querySelector('.hw-rate'), r.dev ? (isNum(hz) ? hz.toFixed(1) + ' Hz' : '—') : '');
  }
  function renderHw(st) {
    const hw = st.hw || {};
    const roles = hw.roles || {};
    const rates = st.rates || {};
    const alerts = st.alerts || [];
    hwRow('hwBase', roles.base, rates.odom_hz, alerts);
    hwRow('hwLidar', roles.lidar, rates.scan_hz, alerts);
    const devs = hw.devices || [];
    const key = JSON.stringify(devs.map((d) => [d.path, d.role, d.state, d.detail]));
    if (key === devKey) return;
    devKey = key;
    const box = $('hwDevices');
    box.textContent = '';
    if (!devs.length) {
      box.textContent = '沒有偵測到任何 USB 序列埠裝置';
      return;
    }
    devs.forEach((d) => {
      const el = document.createElement('div');
      el.className = 'hw-dev-item';
      el.dataset.state = d.state || '';
      const what = d.role ? ROLE_LABEL[d.role] : d.state === 'probing' ? '辨識中…' : '無法辨識';
      el.textContent = d.path + ' · ' + what + (d.product ? ' · ' + d.product : '') + (d.usb_port ? ' · USB ' + d.usb_port : '') +
        (d.state === 'unknown' && d.detail ? '（' + d.detail + '）' : '');
      box.appendChild(el);
    });
  }
  $('hwRescan').addEventListener('click', async () => {
    const r = await post('api/hw/rescan');
    toast(r.ok ? '重新辨識中…' : '失敗：' + r.message, r.ok ? 'ok' : 'error');
  });

  // ------------------------------------------------------------------ system
  function renderSys(st) {
    const s = st.sys || {};
    const t = s.cpu_temp;
    setText($('dTemp'), isNum(t) ? t.toFixed(1) + ' °C' : '—');
    setMeter('mTemp', isNum(t) ? (t - 30) / 55 : null, t >= 80 ? 'bad' : t >= 70 ? 'warn' : '');
    setText($('dCpu'), isNum(s.cpu_pct) ? Math.round(s.cpu_pct) + ' %' : '—');
    setMeter('mCpu', isNum(s.cpu_pct) ? s.cpu_pct / 100 : null, s.cpu_pct > 90 ? 'warn' : '');
    const mf = isNum(s.mem_used) && s.mem_total ? s.mem_used / s.mem_total : null;
    setText($('dMem'), mf != null ? fmtBytes(s.mem_used) + ' / ' + fmtBytes(s.mem_total) : '—');
    setMeter('mMem', mf, mf > 0.9 ? 'warn' : '');
    const df = s.disk_total ? 1 - s.disk_free / s.disk_total : null;
    setText($('dDisk'), fmtBytes(s.disk_free));
    setMeter('mDisk', df, s.disk_free < 2 * 1024 ** 3 ? 'warn' : '');
    const w = s.wifi;
    setText($('dWifi'), w && isNum(w.level_dbm) ? w.level_dbm.toFixed(0) + ' dBm' : '未連線');
    const wf = w && isNum(w.level_dbm) ? (w.level_dbm + 90) / 60 : null;
    setMeter('mWifi', wf, wf != null && wf < 0.3 ? 'bad' : wf != null && wf < 0.5 ? 'warn' : '');
    const pw = s.power || {};
    const pEl = $('dPower');
    setText(pEl, pw.undervolt_now ? '電壓不足' : pw.undervolt_since_boot ? '曾電壓不足' : s.power ? '正常' : '—');
    pEl.className = pw.undervolt_now ? 'bad' : pw.undervolt_since_boot ? 'warnc' : s.power ? 'good' : '';
    setText($('dUptime'), isNum(s.uptime_s) ? '開機 ' + fmtDur(s.uptime_s) : '—');
    setText($('dClients'), isNum(st.clients) ? String(st.clients) : '—');
  }

  // ------------------------------------------------------------------ settings
  const speedEl = $('setSpeed'), speedVal = $('setSpeedVal'), saveBtn = $('setSave');
  let serverSpeed = null, editing = false;
  function renderSpeed() { speedVal.textContent = Number(speedEl.value).toFixed(2) + ' m/s'; }
  function markEdit() {
    editing = serverSpeed == null || Math.abs(Number(speedEl.value) - serverSpeed) > 1e-6;
    saveBtn.disabled = !editing;
    renderSpeed();
  }
  speedEl.addEventListener('input', markEdit);
  async function saveSettings(changes, okMsg) {
    const r = await post('api/settings', { settings: changes });
    toast(r.ok ? okMsg : '儲存失敗：' + r.message, r.ok ? 'ok' : 'error');
    return r.ok;
  }

  // ---- gears (next to the drive controls) + presets (settings tab): set manual_speed
  let gears = [];
  function renderGears() {
    const box = $('gearBox'), pre = $('presetBox');
    if (box.childElementCount !== gears.length) {
      box.textContent = '';
      pre.textContent = '';
      gears.forEach((g) => {
        const b = document.createElement('button');
        b.type = 'button';
        b.className = 'gear';
        b.dataset.speed = g.speed;
        b.textContent = g.label;
        b.title = g.label + ' ' + g.speed.toFixed(2) + ' m/s';
        b.addEventListener('click', async () => {
          b.blur();
          if (serverSpeed != null && Math.abs(serverSpeed - g.speed) < 1e-6) return;
          if (await saveSettings({ manual_speed: g.speed }, '檔位：' + g.label + '（' + g.speed.toFixed(2) + ' m/s）')) {
            serverSpeed = g.speed;
            if (!editing) speedEl.value = g.speed;
            renderSpeed();
            renderGears();
          }
        });
        box.appendChild(b);
        const p = document.createElement('button');
        p.type = 'button';
        p.className = 'btn small';
        p.textContent = g.label + ' ' + g.speed.toFixed(2);
        p.addEventListener('click', () => { speedEl.value = g.speed; markEdit(); });
        pre.appendChild(p);
      });
    }
    box.querySelectorAll('.gear').forEach((b) => {
      b.setAttribute('aria-pressed', String(serverSpeed != null && Math.abs(serverSpeed - Number(b.dataset.speed)) < 1e-6));
    });
  }

  // ---- autostart mode
  let autostart = null;
  function renderAutostart(choices) {
    const box = $('autostartChoice');
    if (choices && box.childElementCount !== choices.length) {
      box.textContent = '';
      choices.forEach((c) => {
        const b = document.createElement('button');
        b.type = 'button';
        b.className = 'ctl-opt';
        b.dataset.val = c[0];
        b.innerHTML = '<b></b>';
        b.querySelector('b').textContent = c[1];
        b.addEventListener('click', async () => {
          b.blur();
          if (c[0] === autostart) return;
          if (await saveSettings({ autostart_mode: c[0] }, '開機自動啟動：' + c[1])) { autostart = c[0]; renderAutostart(); }
        });
        box.appendChild(b);
      });
    }
    box.querySelectorAll('.ctl-opt').forEach((b) => b.setAttribute('aria-pressed', String(b.dataset.val === autostart)));
  }
  saveBtn.addEventListener('click', async () => {
    saveBtn.disabled = true;
    const v = Number(speedEl.value);
    if (await saveSettings({ manual_speed: v }, '已儲存：手動最高速度 ' + v.toFixed(2) + ' m/s')) {
      serverSpeed = v; editing = false; renderGears();
    } else saveBtn.disabled = false;
  });
  window.addEventListener('agv:config', (e) => {
    const sets = (e.detail && e.detail.settings) || {};
    const sc = (e.detail && e.detail.settings_schema) || {};
    if (sc.manual_speed) { speedEl.min = sc.manual_speed.min; speedEl.max = sc.manual_speed.max; }
    if (isNum(sets.manual_speed)) {
      serverSpeed = sets.manual_speed;
      if (!editing) { speedEl.value = serverSpeed; saveBtn.disabled = true; }
      renderSpeed();
    }
    if (Array.isArray(e.detail && e.detail.gears)) gears = e.detail.gears;
    renderGears();
    renderForm(e.detail || {});
    if (typeof sets.autostart_mode === 'string') autostart = sets.autostart_mode;
    renderAutostart(sc.autostart_mode && sc.autostart_mode.choices);
  });

  // ---- generic settings form: every number setting of these groups, from the server schema
  const FORM_GROUPS = ['vehicle', 'nav'];
  let formKey = '';
  function renderForm(cfg) {
    const schema = cfg.settings_schema || {}, values = cfg.settings || {}, groups = cfg.settings_groups || [];
    const box = $('settingsForm');
    const key = JSON.stringify([Object.keys(schema), groups]);
    if (key !== formKey) {
      formKey = key;
      box.textContent = '';
      groups.filter((g) => FORM_GROUPS.indexOf(g[0]) >= 0).forEach((g) => {
        const keys = Object.keys(schema).filter((k) => schema[k].group === g[0] && schema[k].type === 'float');
        if (!keys.length) return;
        const h = document.createElement('h2');
        h.textContent = g[1];
        box.appendChild(h);
        const form = document.createElement('form');
        form.className = 'set-form';
        form.noValidate = true;
        keys.forEach((k) => {
          const s = schema[k];
          const row = document.createElement('label');
          row.className = 'set-field';
          row.innerHTML = '<span class="sf-label"></span><span class="sf-input"><input type="number" inputmode="decimal"><i></i></span><small></small>';
          row.querySelector('.sf-label').textContent = s.label;
          const inp = row.querySelector('input');
          inp.name = k; inp.min = s.min; inp.max = s.max; inp.step = s.step || 'any';
          row.querySelector('i').textContent = s.unit || '';
          row.querySelector('small').textContent = s.help || '';
          inp.addEventListener('input', () => { form.querySelector('button').disabled = !formDirty(form); });
          form.appendChild(row);
        });
        const foot = document.createElement('div');
        foot.className = 'set-foot';
        const note = document.createElement('span');
        note.className = 'hint';
        note.textContent = keys.some((k) => schema[k].apply === 'restart') ? '儲存後，下次啟動模式時生效' : '';
        const btn = document.createElement('button');
        btn.type = 'submit';
        btn.className = 'btn primary small';
        btn.textContent = '儲存';
        btn.disabled = true;
        foot.appendChild(note);
        foot.appendChild(btn);
        form.appendChild(foot);
        form.addEventListener('submit', async (ev) => {
          ev.preventDefault();
          const changes = {};
          form.querySelectorAll('input').forEach((i) => {
            if (i.dataset.server !== i.value) changes[i.name] = Number(i.value);
          });
          if (!Object.keys(changes).length) return;
          btn.disabled = true;
          if (await saveSettings(changes, '已儲存' + g[1] + '（下次啟動模式時生效）')) {
            form.querySelectorAll('input').forEach((i) => { i.dataset.server = i.value; });
          } else btn.disabled = false;
        });
        box.appendChild(form);
      });
    }
    box.querySelectorAll('input[name]').forEach((i) => {
      const v = values[i.name];
      if (!isNum(v)) return;
      const sv = String(v);
      const wasClean = i.dataset.server === undefined || i.value === i.dataset.server;
      i.dataset.server = sv;
      if (wasClean && document.activeElement !== i) i.value = sv;   // keep what the user is typing
    });
  }
  function formDirty(form) {
    return Array.prototype.some.call(form.querySelectorAll('input'), (i) => i.value !== i.dataset.server);
  }

  // ------------------------------------------------------------------ base-board link quality
  function renderLink(st) {
    const bl = st.base_link || {};
    const el = $('baseLink');
    if (!isNum(bl.frames_10s) || !isNum(bl.age) || bl.age > 25) {
      setText(el, '下控板通訊：—');
      el.dataset.level = '';
      return;
    }
    const fps = bl.frames_10s / 10;
    setText(el, '下控板通訊：' + fps.toFixed(1) + ' 幀/秒，最近 10 秒丟棄 ' + bl.dropped_10s + ' 位元組' +
      (bl.dropped_10s ? '（線路雜訊或接觸不良）' : '（良好）'));
    el.dataset.level = bl.dropped_10s > 100 ? 'bad' : bl.dropped_10s ? 'warn' : 'ok';
  }

  // ------------------------------------------------------------------ trends (last 5 min, 1 Hz)
  const TREND_N = 300;
  const trend = { t: [], speed: [], scan: [], odom: [], temp: [] };
  let latest = null;
  function sampleTrend() {
    if (!latest) return;
    const st = latest;
    const push = (k, v) => { trend[k].push(isNum(v) ? v : null); if (trend[k].length > TREND_N) trend[k].shift(); };
    push('speed', st.vel && isNum(st.vel.v) ? Math.abs(st.vel.v) : null);
    push('scan', (st.rates || {}).scan_hz);
    push('odom', (st.rates || {}).odom_hz);
    push('temp', (st.sys || {}).cpu_temp);
  }
  const css = (n) => getComputedStyle(document.documentElement).getPropertyValue(n).trim();
  function drawChart(id, series, opts) {
    const cv = $(id);
    if (!cv) return;
    const w = cv.clientWidth, h = cv.clientHeight;
    if (!w || !h) return;
    const dpr = Math.min(window.devicePixelRatio || 1, 3);
    if (cv.width !== Math.round(w * dpr)) { cv.width = Math.round(w * dpr); cv.height = Math.round(h * dpr); }
    const c = cv.getContext('2d');
    c.setTransform(dpr, 0, 0, dpr, 0, 0);
    c.clearRect(0, 0, w, h);
    let lo = opts.min, hi = opts.max;
    series.forEach((sr) => sr.data.forEach((v) => {
      if (v == null) return;
      if (opts.autoMax && v > hi) hi = v;
      if (opts.autoMin && v < lo) lo = v;
    }));
    if (hi - lo < 1e-6) hi = lo + 1;
    c.strokeStyle = css('--border');
    c.lineWidth = 1;
    c.setLineDash([3, 4]);
    [0.25, 0.5, 0.75].forEach((f) => { c.beginPath(); c.moveTo(0, h * f); c.lineTo(w, h * f); c.stroke(); });
    c.setLineDash([]);
    c.fillStyle = css('--muted');
    c.font = '10px ' + css('--mono');
    c.textBaseline = 'top';
    c.fillText(opts.fmt(hi), 3, 2);
    c.textBaseline = 'bottom';
    c.fillText(opts.fmt(lo), 3, h - 2);
    series.forEach((sr) => {
      const n = sr.data.length;
      if (n < 2) return;
      c.strokeStyle = css(sr.color);
      c.lineWidth = 2;
      c.lineJoin = 'round';
      c.beginPath();
      let pen = false;
      sr.data.forEach((v, i) => {
        if (v == null) { pen = false; return; }
        const x = w - (n - 1 - i) * (w / (TREND_N - 1));
        const y = h - (Math.max(lo, Math.min(hi, v)) - lo) / (hi - lo) * (h - 4) - 2;
        if (pen) c.lineTo(x, y); else c.moveTo(x, y);
        pen = true;
      });
      c.stroke();
    });
  }
  const last = (a) => { for (let i = a.length - 1; i >= 0; i--) if (a[i] != null) return a[i]; return null; };
  function drawTrends() {
    const visible = window.AGVUI && window.AGVUI.drawerVisible() && window.AGVUI.curTab() === 'dash';
    if (!visible) return;
    drawChart('trSpeed', [{ data: trend.speed, color: '--accent' }],
      { min: 0, max: 0.3, autoMax: true, fmt: (v) => v.toFixed(2) + ' m/s' });
    drawChart('trRates', [{ data: trend.odom, color: '--ok' }, { data: trend.scan, color: '--cv-laser' }],
      { min: 0, max: 22, autoMax: true, fmt: (v) => v.toFixed(0) + ' Hz' });
    drawChart('trTemp', [{ data: trend.temp, color: '--warn' }],
      { min: 30, max: 60, autoMax: true, autoMin: true, fmt: (v) => v.toFixed(0) + ' °C' });
    const sp = last(trend.speed), sc = last(trend.scan), od = last(trend.odom), tp = last(trend.temp);
    setText($('tvSpeed'), sp != null ? sp.toFixed(2) + ' m/s' : '—');
    setText($('tvRates'), '下控板 ' + (od != null ? od.toFixed(0) : '—') + ' Hz · 光達 ' + (sc != null ? sc.toFixed(1) : '—') + ' Hz');
    setText($('tvTemp'), tp != null ? tp.toFixed(1) + ' °C' : '—');
  }
  setInterval(() => { sampleTrend(); drawTrends(); }, 1000);
  window.addEventListener('agv:tab', (e) => { if (e.detail === 'dash') setTimeout(drawTrends, 50); });
  window.addEventListener('resize', () => setTimeout(drawTrends, 50));

  // ------------------------------------------------------------------ system info + restart
  function fmtTime(t) {
    const d = new Date(t * 1000);
    const p = (n) => String(n).padStart(2, '0');
    return (d.getMonth() + 1) + '/' + d.getDate() + ' ' + p(d.getHours()) + ':' + p(d.getMinutes());
  }
  window.addEventListener('agv:config', (e) => {
    const v = (e.detail && e.detail.version) || {};
    setText($('sysCommit'), v.commit || '—');
    setText($('sysRos'), v.ros ? 'ROS 2 ' + v.ros + (v.python ? ' · Python ' + v.python : '') : '—');
    setText($('sysStarted'), isNum(v.started) ? fmtTime(v.started) : '—');
  });
  $('sysRestart').addEventListener('click', async () => {
    if (!window.confirm('重新啟動網頁服務？正在執行的模式會先停止，車子會停下。')) return;
    const r = await post('api/system/restart');
    toast(r.ok ? r.message : '失敗：' + r.message, r.ok ? 'ok' : 'error');
  });

  // ------------------------------------------------------------------ state stream
  let pending = null;
  window.addEventListener('agv:state', (e) => {
    pending = e.detail;
    latest = e.detail;
    renderAlerts(pending.alerts);            // cheap; keeps chip / banner immediate
  });
  // the heavier dashboard redraw at most 2x per second
  setInterval(() => {
    if (!pending) return;
    const st = pending;
    pending = null;
    renderVehicle(st);
    renderHw(st);
    renderSys(st);
    renderLink(st);
    setText($('sysUptime'), isNum((st.sys || {}).uptime_s) ? fmtDur(st.sys.uptime_s) : '—');
  }, 500);
  window.addEventListener('agv:tab', () => { alertKey = ''; });
})();
