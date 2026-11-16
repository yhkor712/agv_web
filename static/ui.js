/* Layout behaviour for the AGV panel: drawer + tabs, top-bar mode/rate pills, log badge,
   full screen, rotate hint. Purely presentational: it only reads what app.js renders into the
   DOM (MutationObserver) and never touches driving, E-STOP or API logic. */
(function () {
  'use strict';
  const $ = (id) => document.getElementById(id);
  const body = document.body;
  const store = {
    get(k) { try { return localStorage.getItem('agv.' + k); } catch (e) { return null; } },
    set(k, v) { try { localStorage.setItem('agv.' + k, v); } catch (e) { /* private mode etc. */ } },
  };

  // ------------------------------------------------------------------ drawer
  const docked = window.matchMedia('(min-width: 1100px) and (min-height: 560px)');
  const drawerBtn = $('drawerBtn');
  const scrim = $('scrim');

  function drawerVisible() {
    return docked.matches ? !body.classList.contains('drawer-collapsed') : body.classList.contains('drawer-open');
  }
  function renderDrawer() {
    const vis = drawerVisible();
    drawerBtn.setAttribute('aria-expanded', String(vis));
    scrim.hidden = docked.matches || !vis;
    $('drawer').setAttribute('aria-hidden', String(!vis));
    if (vis) onTabShown(curTab);
  }
  function setDrawer(open) {
    if (docked.matches) {
      body.classList.toggle('drawer-collapsed', !open);
      store.set('collapsed', open ? '0' : '1');
    } else {
      body.classList.toggle('drawer-open', open);
    }
    renderDrawer();
  }
  function openDrawer(tab) {
    if (tab) selectTab(tab);
    setDrawer(true);
  }
  drawerBtn.addEventListener('click', () => setDrawer(!drawerVisible()));
  $('drawerClose').addEventListener('click', () => setDrawer(false));
  scrim.addEventListener('click', () => setDrawer(false));
  document.addEventListener('keydown', (e) => {
    if (e.key === 'Escape' && !docked.matches && drawerVisible()) setDrawer(false);
  });
  const onDockChange = () => {
    body.classList.remove('drawer-open');
    body.classList.toggle('drawer-collapsed', store.get('collapsed') === '1');
    renderDrawer();
  };
  if (docked.addEventListener) docked.addEventListener('change', onDockChange);
  else if (docked.addListener) docked.addListener(onDockChange);

  // ------------------------------------------------------------------ tabs
  const tabs = Array.prototype.slice.call(document.querySelectorAll('.tab'));
  const panels = Array.prototype.slice.call(document.querySelectorAll('.tab-panel'));
  let curTab = 'dash';
  function selectTab(name) {
    if (!tabs.some((t) => t.dataset.tab === name)) name = 'dash';
    curTab = name;
    tabs.forEach((t) => t.setAttribute('aria-selected', String(t.dataset.tab === name)));
    panels.forEach((p) => { p.hidden = p.dataset.tab !== name; });
    store.set('tab', name);
    if (drawerVisible()) onTabShown(name);
    window.dispatchEvent(new CustomEvent('agv:tab', { detail: name }));
  }
  function onTabShown(name) {
    if (name === 'log') {
      $('logBadge').hidden = true;
      $('logBadge').className = 'tab-badge';
      const log = $('log');
      if ($('logAuto').checked) requestAnimationFrame(() => { log.scrollTop = log.scrollHeight; });
    }
  }
  // No arrow-key tab switching: app.js owns the arrow keys (window capture) for driving.
  tabs.forEach((t) => t.addEventListener('click', () => { selectTab(t.dataset.tab); t.blur(); }));

  // ------------------------------------------------------------------ mode pill (from #procList)
  const modeChip = $('modeChip');
  const PRIORITY = { stopping: 3, starting: 2, running: 1 };
  function renderMode() {
    let best = null;
    document.querySelectorAll('#procList .proc').forEach((row) => {
      const ph = row.dataset.phase || (row.classList.contains('running') ? 'running' : '');
      if (!PRIORITY[ph]) return;
      if (!best || PRIORITY[ph] > PRIORITY[best.ph]) best = { ph: ph, row: row };
    });
    let text = '未啟動', phase = '';
    if (best) {
      const nm = best.row.querySelector('.nm');
      const label = (nm ? nm.textContent : best.row.dataset.name || '').replace(/（.*?）|\(.*?\)/g, '').trim();
      phase = best.ph;
      text = label + (phase === 'starting' ? ' 啟動中' : phase === 'stopping' ? ' 停止中' : '');
    }
    if ($('modeText').textContent !== text) $('modeText').textContent = text;
    modeChip.dataset.phase = phase;
  }
  modeChip.addEventListener('click', () => openDrawer('mode'));
  new MutationObserver(renderMode).observe($('procList'), {
    subtree: true, childList: true, characterData: true, attributes: true, attributeFilter: ['class', 'data-phase'],
  });

  // ------------------------------------------------------------------ rate pills (from status tab)
  function mirrorRate(srcId, pillId) {
    const src = $(srcId), pill = $(pillId), out = pill.querySelector('b');
    const render = () => {
      const t = (src.textContent || '—').replace(/\s*Hz$/, '');
      if (out.textContent !== t) out.textContent = t;
      pill.classList.toggle('good', src.classList.contains('good'));
      pill.classList.toggle('bad', src.classList.contains('bad'));
    };
    new MutationObserver(render).observe(src, { childList: true, characterData: true, subtree: true, attributes: true, attributeFilter: ['class'] });
    render();
  }
  mirrorRate('stScanHz', 'rateScan');
  mirrorRate('stOdomHz', 'rateOdom');

  // ------------------------------------------------------------------ log badge
  new MutationObserver((recs) => {
    if (drawerVisible() && curTab === 'log') return;
    let lvl = null;
    recs.forEach((r) => r.addedNodes.forEach((n) => {
      if (!n.classList) return;
      if (n.classList.contains('error')) lvl = 'error';
      else if (n.classList.contains('warn') && lvl !== 'error') lvl = 'warn';
    }));
    if (!lvl) return;
    const b = $('logBadge');
    if (lvl === 'error' || b.hidden) b.className = 'tab-badge' + (lvl === 'error' ? ' error' : '');
    b.hidden = false;
  }).observe($('log'), { childList: true });

  // ------------------------------------------------------------------ full screen (Android etc.)
  const fsBtn = $('fsBtn');
  const root = document.documentElement;
  const canFs = !!(document.fullscreenEnabled && root.requestFullscreen);
  fsBtn.hidden = !canFs;
  function renderFs() {
    fsBtn.setAttribute('aria-pressed', String(!!document.fullscreenElement));
    fsBtn.title = document.fullscreenElement ? '離開全螢幕' : '全螢幕';
  }
  fsBtn.addEventListener('click', async () => {
    try {
      if (document.fullscreenElement) await document.exitFullscreen();
      else {
        await root.requestFullscreen({ navigationUI: 'hide' });
        if (screen.orientation && screen.orientation.lock) screen.orientation.lock('landscape').catch(() => {});
      }
    } catch (e) { /* not allowed: ignore */ }
  });
  document.addEventListener('fullscreenchange', renderFs);

  // ------------------------------------------------------------------ rotate hint (phones in portrait)
  const portraitPhone = window.matchMedia('(orientation: portrait) and (max-width: 700px) and (pointer: coarse)');
  const rotateHint = $('rotateHint');
  function renderRotate() { rotateHint.hidden = !portraitPhone.matches || store.get('rotateOk') === '1'; }
  rotateHint.addEventListener('click', (e) => {
    if (!e.target.closest('[data-act="dismiss"]')) return;
    store.set('rotateOk', '1');
    renderRotate();
  });
  if (portraitPhone.addEventListener) portraitPhone.addEventListener('change', renderRotate);
  else if (portraitPhone.addListener) portraitPhone.addListener(renderRotate);

  // ------------------------------------------------------------------ control mode
  // dual = throttle (left thumb) + steering (right thumb); joy = single joystick (mouse).
  // Default: dual on touch screens, joystick with a mouse.
  const ctlOpts = Array.prototype.slice.call(document.querySelectorAll('.ctl-opt'));
  function setCtl(mode) {
    if (mode !== 'dual' && mode !== 'joy') mode = window.matchMedia('(pointer: coarse)').matches ? 'dual' : 'joy';
    body.dataset.ctl = mode;
    ctlOpts.forEach((b) => b.setAttribute('aria-pressed', String(b.dataset.ctl === mode)));
    window.dispatchEvent(new Event('resize'));   // re-place slider knobs / canvas
  }
  ctlOpts.forEach((b) => b.addEventListener('click', () => {
    store.set('ctl', b.dataset.ctl);
    setCtl(b.dataset.ctl);
    b.blur();
  }));

  // ------------------------------------------------------------------ wide drawer (dashboard)
  const wideBtn = $('drawerWide');
  function setWide(on) {
    body.classList.toggle('drawer-wide', on);
    wideBtn.setAttribute('aria-pressed', String(on));
    store.set('wide', on ? '1' : '0');
    window.dispatchEvent(new Event('resize'));
  }
  wideBtn.addEventListener('click', () => { setWide(!body.classList.contains('drawer-wide')); wideBtn.blur(); });

  // for dashboard.js (alert chip / banner open the dashboard)
  window.AGVUI = { openDrawer: openDrawer, curTab: () => curTab, drawerVisible: drawerVisible };

  // ------------------------------------------------------------------ boot
  setWide(store.get('wide') === '1');
  setCtl(store.get('ctl'));
  body.classList.toggle('drawer-collapsed', store.get('collapsed') === '1');
  selectTab(store.get('tab') || 'mode');
  renderDrawer();
  renderMode();
  renderFs();
  renderRotate();
})();
