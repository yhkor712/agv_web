/* Saved places of the selected map: list, save the robot's current pose, delete, navigate to.
   Places are drawn on the map by app.js (window.AGVMAP.setPlaces). */
(function () {
  'use strict';
  const $ = (id) => document.getElementById(id);
  const isNum = (v) => typeof v === 'number' && isFinite(v);
  let places = [];
  let mapName = '';
  let busy = false;

  function toast(msg, kind) {
    const el = document.createElement('div');
    el.className = 'toast ' + (kind || '');
    el.textContent = msg;
    $('toasts').appendChild(el);
    setTimeout(() => { el.classList.add('out'); setTimeout(() => el.remove(), 400); }, 3200);
  }
  async function call(method, url, body) {
    try {
      const r = await fetch(url, {
        method: method,
        headers: body ? { 'Content-Type': 'application/json' } : {},
        body: body ? JSON.stringify(body) : undefined,
      });
      const d = await r.json().catch(() => ({}));
      return { ok: r.ok && d.ok !== false, message: d.message || (r.ok ? '' : 'HTTP ' + r.status), data: d };
    } catch (e) {
      return { ok: false, message: '連線失敗' };
    }
  }

  function render() {
    setMapLabel();
    const box = $('placeList');
    box.textContent = '';
    if (!places.length) {
      const p = document.createElement('div');
      p.className = 'map-empty';
      p.textContent = '這張地圖還沒有常用地點';
      box.appendChild(p);
    }
    places.forEach((p) => {
      const row = document.createElement('div');
      row.className = 'place-item';
      const info = document.createElement('div');
      info.className = 'map-info';
      const nm = document.createElement('div');
      nm.className = 'map-name';
      nm.textContent = p.name;
      const meta = document.createElement('div');
      meta.className = 'map-meta';
      meta.textContent = 'x ' + p.x.toFixed(2) + '  y ' + p.y.toFixed(2) +
        (isNum(p.yaw) ? '  ' + Math.round(p.yaw * 180 / Math.PI) + '°' : '');
      info.appendChild(nm);
      info.appendChild(meta);
      const go = document.createElement('button');
      go.type = 'button';
      go.className = 'btn small primary';
      go.textContent = '前往';
      go.addEventListener('click', async () => {
        go.disabled = true;
        const r = await call('POST', 'api/places/go', { id: p.id });
        toast(r.ok ? r.message : '無法前往：' + r.message, r.ok ? 'ok' : 'error');
        go.disabled = false;
      });
      const del = document.createElement('button');
      del.type = 'button';
      del.className = 'btn small danger';
      del.textContent = '刪除';
      del.addEventListener('click', async () => {
        if (!window.confirm('刪除地點「' + p.name + '」？')) return;
        const r = await call('POST', 'api/places/delete', { id: p.id });
        if (r.ok) setPlaces(r.data.places);
        else toast('刪除失敗：' + r.message, 'error');
      });
      row.appendChild(info);
      row.appendChild(go);
      row.appendChild(del);
      box.appendChild(row);
    });
  }
  function setMapLabel() { $('placesMap').textContent = mapName ? '地圖：' + mapName : ''; }
  function setPlaces(list) {
    places = Array.isArray(list) ? list : [];
    if (window.AGVMAP) window.AGVMAP.setPlaces(places);
    render();
  }
  async function load() {
    if (busy) return;
    busy = true;
    const r = await call('GET', 'api/places');
    busy = false;
    if (!r.ok) return;
    mapName = r.data.map || '';
    setPlaces(r.data.places);
  }

  $('placeForm').addEventListener('submit', async (e) => {
    e.preventDefault();
    const name = $('placeName').value.trim();
    if (!name) { toast('請先輸入地點名稱', 'error'); $('placeName').focus(); return; }
    $('placeSave').disabled = true;
    const r = await call('POST', 'api/places', { name: name });
    $('placeSave').disabled = false;
    if (r.ok) {
      $('placeName').value = '';
      $('placeName').blur();
      setPlaces(r.data.places);
      toast(r.message, 'ok');
    } else toast('無法儲存：' + r.message, 'error');
  });

  // reload when the map list changes (selection, rename, delete) or the maps tab is opened,
  // and now and then (another panel may have added a place)
  window.addEventListener('agv:maps', load);
  window.addEventListener('agv:tab', (e) => { if (e.detail === 'maps') load(); });
  setInterval(() => { if (!document.hidden) load(); }, 15000);
  load();
})();
