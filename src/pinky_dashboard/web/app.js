'use strict';
// Pinky 서빙 관제 대시보드 — 상태는 /api/events(SSE)로 받고, 명령은 POST /api/...
const $ = (id) => document.getElementById(id);
const deg = (r) => r * 180 / Math.PI;
const fmt = (v, d = 1) => (v === null || v === undefined || Number.isNaN(v)) ? '—' : Number(v).toFixed(d);
let S = null;                    // last state: { robots: [snapshot, ...] }
let R = null;                    // snapshot of the selected robot
let SEL = null;                  // selected robot id (서빙 1 / 서빙 2)
let lastMsg = 0;

// ------------------------------------------------------------------ helpers
async function api(path, body = {}) {
  const res = await fetch(path, { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body) });
  const data = await res.json().catch(() => ({ error: res.statusText }));
  if (!res.ok) throw new Error(data.error || res.statusText);
  return data.result;
}
// calibration requests always name the selected robot
function rapi(path, body = {}) { return api(path, Object.assign({}, body, { robot: SEL })); }
function robotName(id) { const r = S && S.robots.find((x) => x.id === id); return r ? r.name : id; }
function toast(text, err = false) {
  const el = document.createElement('div');
  el.textContent = text;
  if (err) el.className = 'err';
  $('toast').appendChild(el);
  setTimeout(() => el.remove(), err ? 6000 : 3000);
}
async function act(btn, fn, okText) {
  if (btn) btn.disabled = true;
  try { const r = await fn(); if (okText) toast(typeof okText === 'function' ? okText(r) : okText); return r; }
  catch (e) { toast(e.message, true); }
  finally { if (btn) btn.disabled = false; }
}
function segValue(id) { return $(id).querySelector('.active').dataset.v; }
function bindSeg(id, onChange) {
  $(id).addEventListener('click', (e) => {
    const b = e.target.closest('button'); if (!b) return;
    $(id).querySelectorAll('button').forEach((x) => x.classList.toggle('active', x === b));
    if (onChange) onChange(b.dataset.v);
  });
}
function esc(s) { return String(s).replace(/[&<>"]/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' }[c])); }

// ------------------------------------------------------------------ navigation
const TITLES = { overview: '개요', launch: '실행', monitor: '관제', command: '명령', calib: '캘리브레이션' };
function show(page, tab) {
  if (page !== 'command') teleopEnd();          // never keep driving a robot from a hidden page
  document.querySelectorAll('#nav a').forEach((a) => a.classList.toggle('active', a.dataset.page === page));
  document.querySelectorAll('.page').forEach((p) => { p.hidden = p.id !== 'page-' + page; });
  $('page-title').textContent = TITLES[page] || page;
  if (page === 'calib') {
    tab = tab || currentTab();
    document.querySelectorAll('#calib-tabs button').forEach((b) => b.classList.toggle('active', b.dataset.tab === tab));
    document.querySelectorAll('.tab').forEach((t) => { t.hidden = t.id !== 'tab-' + tab; });
  }
  const wasMonitor = document.body.dataset.page === 'monitor';
  document.body.dataset.page = page;
  if (ES && wasMonitor !== (page === 'monitor')) connect();     // 관제 needs the heavy map data
  updateMonitorStreams();
  history.replaceState(null, '', '#' + page + '/' + (page === 'calib' ? (tab || currentTab()) : '-') + (SEL ? '/' + SEL : ''));
  updateStream();
}
function currentTab() { const b = document.querySelector('#calib-tabs button.active'); return b ? b.dataset.tab : 'odom'; }
function currentPage() { const a = document.querySelector('#nav a.active'); return a ? a.dataset.page : 'calib'; }
$('nav').addEventListener('click', (e) => { const a = e.target.closest('a'); if (a) show(a.dataset.page); });
$('calib-tabs').addEventListener('click', (e) => { const b = e.target.closest('button'); if (b) show('calib', b.dataset.tab); });

// ------------------------------------------------------------------ live state
let ES = null;
function connect() {
  if (ES) ES.close();
  ES = new EventSource('/api/events?view=' + currentPage() + (SEL ? '&detail=' + encodeURIComponent(SEL) : ''));
  ES.onmessage = (e) => {
    lastMsg = Date.now(); S = JSON.parse(e.data);
    // layout regenerated (generate): fetch the new map once, then redraw
    if (S.map_version && MAP && MAP.version !== S.map_version && !mapLoading) {
      mapLoading = true; loadMap().finally(() => { mapLoading = false; });
    }
    render(S);
  };
  ES.onerror = () => { ES.close(); ES = null; setTimeout(connect, 1500); };
}
function selectRobot(id) {
  if (id === SEL) return;
  SEL = id;
  // per-robot UI caches
  paramsShown = null; trialsSig = ''; boardShown = false; thumbsSig = ''; imuTopicShown = false; logSig = '';
  gyroHist.length = 0;
  streamOn = false;
  show(currentPage());
  connect();
  if (S) render(S);
}
setInterval(() => {
  const ok = Date.now() - lastMsg < 2000;
  $('conn-dot').className = 'dot ' + (ok ? 'ok' : 'bad');
  $('conn-text').textContent = ok ? '대시보드 서버 연결됨' : '서버 연결 끊김';
}, 500);

const TOPIC_LABEL = { odom: 'odom', scan: 'scan', camera: 'camera', imu: 'imu', ground_truth: 'ground truth', battery: 'battery' };
function topicState(t) {
  if (t.age === null) return 'bad';
  return t.age < 1.5 ? 'ok' : 'warn';
}
function chip(k, t) {
  return `<span class="chip" title="${esc(t.name)}"><span class="dot ${topicState(t)}"></span>${TOPIC_LABEL[k] || k} <b>${t.age !== null && t.age < 1.5 ? fmt(t.hz, 0) : '—'}</b></span>`;
}
function robotStatus(r) {
  if (!r.alive) return ['bad', '연결 안 됨'];
  if (r.busy) return ['warn', '시험 중'];
  return ['ok', '연결됨'];
}
let robotsSig = '';
function render(s) {
  if (!SEL || !s.robots.find((x) => x.id === SEL)) { SEL = s.robots[0].id; connect(); }
  R = s.robots.find((x) => x.id === SEL);
  document.documentElement.style.setProperty('--robot', R.color || '#2f80ed');
  // header: one pill per robot, each with its own stop
  $('robot-pills').innerHTML = s.robots.map((r) => {
    const [st] = robotStatus(r);
    return `<div class="pill" style="--c:${r.color}"><span class="dot ${st}"></span><span class="nm">${esc(r.name)}</span>
      ${['odom', 'scan', 'camera', 'imu'].map((k) => chip(k, r.topics[k])).join('')}
      <span class="chip">🔋 <b>${r.battery !== null ? fmt(r.battery, 1) + 'V' : '—'}</b></span>
      <button class="stop" data-stop="${r.id}" title="${esc(r.name)}만 정지">정지</button></div>`;
  }).join('');
  // sidebar robot list + calibration switcher (rebuilt only on change)
  const sig = JSON.stringify(s.robots.map((r) => [r.id, r.alive, r.busy, r.battery && r.battery.toFixed(1), SEL]));
  if (sig !== robotsSig) {
    robotsSig = sig;
    $('side-robots').innerHTML = s.robots.map((r) => {
      const [st, txt] = robotStatus(r);
      return `<div class="side-robot ${r.id === SEL ? 'sel' : ''}" data-robot="${r.id}"><span class="sw" style="background:${r.color}"></span>
        <span class="nm">${esc(r.name)}</span><span class="dot ${st}"></span>
        <span class="sub">${txt} · domain ${r.domain_id}${r.namespace !== '/' ? ' · ' + esc(r.namespace) : ''}</span></div>`;
    }).join('');
    $('robot-switch').innerHTML = s.robots.map((r) => {
      const [st, txt] = robotStatus(r);
      const od = r.odometry.saved;
      return `<button class="${r.id === SEL ? 'sel' : ''}" data-robot="${r.id}" style="--c:${r.color}">
        <span class="sw" style="background:${r.color}"></span><b>${esc(r.name)}</b><span class="dot ${st}"></span>
        <small>${txt} · ROS_DOMAIN_ID ${r.domain_id} · ${od ? '오도메트리 보정됨' : '보정 전'}${r.camera.result ? ' · 카메라 보정됨' : ''}</small></button>`;
    }).join('');
  }
  $('calib-file').textContent = R.calib_file;
  $('log-robot').textContent = R.name;
  renderLog(R.log);
  if (currentPage() === 'overview') renderOverview(s);
  if (currentPage() === 'launch') { renderStartup(s); renderLaunch(s); }
  if (currentPage() === 'monitor') renderMonitor(s);
  if (currentPage() === 'command') renderCommand(s);
  if (currentPage() === 'calib') {
    const tab = currentTab();
    if (tab === 'odom') renderOdom(R);
    if (tab === 'camera') renderCamera(R);
    if (tab === 'imu') renderImu(R);
  }
  imuHistory(R);
}
document.addEventListener('click', (e) => {
  const st = e.target.closest('[data-stop]');
  if (st) { act(st, () => api('/api/estop', { robot: st.dataset.stop }), robotName(st.dataset.stop) + ' 정지'); return; }
  const r = e.target.closest('[data-robot]');
  if (r) selectRobot(r.dataset.robot);
});
let logSig = '';
function renderLog(log) {
  const sig = log.length + (log.length ? log[log.length - 1].t + log[log.length - 1].text : '');
  if (sig === logSig) return;
  logSig = sig;
  const html = log.slice().reverse().map((l) => `<div class="${l.level}"><span class="t">${l.t}</span>${esc(l.text)}</div>`).join('');
  $('calib-log').innerHTML = html;
}

// ------------------------------------------------------------------ overview
function renderOverview(s) {
  $('ov-robots').innerHTML = s.robots.map((r) => {
    const [st, txt] = robotStatus(r);
    const o = r.odom, g = r.gt, od = r.odometry.saved, cr = r.camera.result, ir = r.imu_calib.result;
    const topics = Object.values(r.topics).map((t) =>
      `<tr><td><span class="dot ${topicState(t)}" style="display:inline-block;margin-right:6px"></span>${esc(t.name)}</td><td>${fmt(t.hz, 1)}</td><td>${t.age === null ? '없음' : fmt(t.age, 1) + ' s'}</td></tr>`).join('');
    const log = r.log.slice(-8).reverse().map((l) => `<div class="${l.level}"><span class="t">${l.t}</span>${esc(l.text)}</div>`).join('');
    return `<div class="card robot-card" style="--c:${r.color}">
      <h2><span class="dot ${st}"></span>${esc(r.name)} <span class="tag">${txt}</span><span class="tag">ROS_DOMAIN_ID ${r.domain_id}</span>
        <button class="ghost tiny" data-robot="${r.id}" onclick="show('calib')">캘리브레이션 →</button></h2>
      <dl class="kv">
        <dt>odom</dt><dd>${o ? `x ${fmt(o[0], 3)} · y ${fmt(o[1], 3)} · ${fmt(deg(o[2]), 1)}°` : '—'}</dd>
        <dt>ground truth</dt><dd>${g ? `x ${fmt(g[0], 3)} · y ${fmt(g[1], 3)} · ${fmt(deg(g[2]), 1)}°` : '— (시뮬 전용)'}</dd>
        <dt>속도</dt><dd>${fmt(r.odom_twist[0], 3)} m/s · ${fmt(r.odom_twist[1], 2)} rad/s</dd>
        <dt>배터리</dt><dd>${r.battery !== null ? fmt(r.battery, 2) + ' V' : '—'}</dd>
        <dt>라이다 최근접</dt><dd>${r.scan && r.scan.min !== null ? fmt(r.scan.min, 3) + ' m' : '—'}</dd>
      </dl>
      <div class="sect"><h3>캘리브레이션</h3><dl class="kv">
        <dt>wheel_radius</dt><dd>${od ? fmt(od.wheel_radius * 1000, 3) + ' mm' : '저장 안 됨'}</dd>
        <dt>wheel_separation</dt><dd>${od ? fmt(od.wheel_separation * 1000, 3) + ' mm' : '저장 안 됨'}</dd>
        <dt>카메라</dt><dd>${cr ? `RMS ${fmt(cr.rms, 3)} px · ${cr.width}×${cr.height}` : '없음'}</dd>
        <dt>IMU</dt><dd>${ir ? `|a| ${fmt(ir.accel_norm, 3)} · bias z ${fmt(ir.gyro_bias[2], 4)}` : '없음'}</dd></dl></div>
      <div class="sect"><h3>토픽</h3><table class="tbl"><tr><th>토픽</th><th>Hz</th><th>마지막</th></tr>${topics}</table></div>
      <div class="sect"><h3>로그</h3><div class="log">${log}</div></div></div>`;
  }).join('');
}
// ------------------------------------------------------------------ 관제 (monitor)
let MAP = null, mapImg = null, mapLoading = false;
const layers = { scan: true, plan: true, trail: true, gt: true, poses: false, exits: true };
const NAV_LABEL = { idle: '멈춤', navigating: '이동 중', succeeded: '도착', aborted: '실패', canceled: '취소됨', canceling: '취소 중' };
const SRC_LABEL = { amcl: 'AMCL', ground_truth: '시뮬 실제 위치', odom: 'odom (시작 위치 기준)' };
const COLL_LABEL = { 0: '정상 (라이다)', 1: '정지', 2: '감속', 3: '닿기 전 감속', 4: '속도 제한' };
const NEAR_WARN = 0.6, NEAR_BAD = 0.45;      // m between robot centres (turning diameter with tray ≈ 0.43)

async function loadMap() {
  try {
    MAP = await (await fetch('/api/map')).json();
    if (MAP.error) { MAP = null; return; }
    $('map-src').textContent = MAP.source;
    const img = new Image();
    await new Promise((ok, bad) => {      // onload, not img.decode(): decode() can stay pending in a hidden tab
      img.onload = ok; img.onerror = bad;
      img.src = '/api/map.png?v=' + encodeURIComponent(MAP.version || '');
    });
    // recolour for the dark theme: free -> panel, occupied -> light, unknown -> darker
    const c = document.createElement('canvas'); c.width = img.width; c.height = img.height;
    const x = c.getContext('2d'); x.drawImage(img, 0, 0);
    const d = x.getImageData(0, 0, c.width, c.height);
    for (let i = 0; i < d.data.length; i += 4) {
      const v = d.data[i];
      const rgb = v > 230 ? [26, 34, 48] : v < 100 ? [196, 206, 220] : [12, 16, 22];
      d.data[i] = rgb[0]; d.data[i + 1] = rgb[1]; d.data[i + 2] = rgb[2];
    }
    x.putImageData(d, 0, 0);
    mapImg = c;
  } catch (e) { MAP = null; }
}
$('map-tools').addEventListener('change', (e) => { const k = e.target.dataset.layer; if (k) { layers[k] = e.target.checked; if (S) drawMap(S); } });

function mapView() {
  const cv = $('map');
  const res = MAP.resolution, W = MAP.width * res, H = MAP.height * res;
  // fit both the card width and the visible height (header + strip + card title ≈ 260 px)
  const cssW = cv.clientWidth, pad = 14;
  const maxH = Math.max(320, window.innerHeight - 260);
  const k = Math.min((cssW - 2 * pad) / W, (maxH - 2 * pad) / H);
  const cssH = H * k + 2 * pad;
  const left = (cssW - W * k) / 2;
  const dpr = window.devicePixelRatio || 1;
  if (cv.width !== Math.round(cssW * dpr) || cv.height !== Math.round(cssH * dpr)) {
    cv.width = Math.round(cssW * dpr); cv.height = Math.round(cssH * dpr); cv.style.height = cssH + 'px';
  }
  const ox = MAP.origin[0], oy = MAP.origin[1];
  return {
    k, dpr, cssW, cssH,
    X: (x) => left + (x - ox) * k,
    Y: (y) => pad + (oy + H - y) * k,
    inv: (px, py) => [ox + (px - left) / k, oy + H - (py - pad) / k],
  };
}
function drawMap(s) {
  if (!MAP || !mapImg) return;
  const v = mapView(), cv = $('map'), ctx = cv.getContext('2d');
  ctx.setTransform(v.dpr, 0, 0, v.dpr, 0, 0);
  ctx.clearRect(0, 0, v.cssW, v.cssH);
  ctx.imageSmoothingEnabled = false;
  const res = MAP.resolution;
  ctx.drawImage(mapImg, v.X(MAP.origin[0]), v.Y(MAP.origin[1] + MAP.height * res), MAP.width * res * v.k, MAP.height * res * v.k);
  // furniture at its real size (the 1 cm grid underneath merges gaps under a cell, e.g. 15 mm chair ~ table)
  const FURN = { table: ['#c9d2df', '#0d1118'], seat: ['#9aa6b8', '#0d1118'], back: ['#6f7b8d', '#0d1118'] };
  (MAP.furniture || []).forEach((f) => {
    const [x0, y0, x1, y1] = f.rect, [fill, line] = FURN[f.kind] || FURN.seat;
    ctx.fillStyle = fill; ctx.strokeStyle = line; ctx.lineWidth = 1;
    ctx.fillRect(v.X(x0), v.Y(y1), (x1 - x0) * v.k, (y1 - y0) * v.k);
    ctx.strokeRect(v.X(x0), v.Y(y1), (x1 - x0) * v.k, (y1 - y0) * v.k);
  });
  // zones and tables
  MAP.zones.forEach((z) => {
    const [x0, y0, x1, y1] = z.rect;
    // pickup zones are not fixed per robot: a zone takes the colour of the robot standing in it
    const inZone = (r) => { const p = r.gt || (r.monitor && r.monitor.pose); return p && p[0] >= x0 - 0.05 && p[0] <= x1 + 0.05 && p[1] >= y0 - 0.05 && p[1] <= y1 + 0.05; };
    const owner = /^pickup_/.test(z.name) ? s.robots.find(inZone) : null;
    const col = owner ? owner.color : z.color;
    ctx.fillStyle = col + '26'; ctx.strokeStyle = col + 'aa'; ctx.lineWidth = 1; ctx.setLineDash(owner ? [5, 3] : []);
    const poly = z.poly || [[x0, y0], [x1, y0], [x1, y1], [x0, y1]];   // tilted pickup zones (2026-12-23)
    ctx.beginPath(); poly.forEach(([x, y], i) => (i ? ctx.lineTo(v.X(x), v.Y(y)) : ctx.moveTo(v.X(x), v.Y(y))));
    ctx.closePath(); ctx.fill(); ctx.stroke();
    ctx.setLineDash([]);
    ctx.fillStyle = col; ctx.font = '600 11px system-ui';
    // pickup_1 -> 픽업 1, pickup_2 -> 픽업 2 (either robot: the free one on the side it comes out on)
    const wn = /^pickup_(\d+)$/.exec(z.name);
    const one = MAP.oneway ? (z.name === 'wait_1' ? '대기존' : z.name === 'yield_1' ? '양보존' : wn ? '픽업존' : null) : null;
    ctx.fillText(one || (wn ? '픽업 ' + wn[1] : z.name), v.X(x0) + 4, v.Y(y1) + 13);
  });
  // U-turn exits (serve_tour): inner lane = usual way out, outer lane (dashed) = round the give-way pocket
  if (layers.exits) {
    const line = (pts) => { ctx.beginPath(); pts.forEach(([x, y], i) => (i ? ctx.lineTo(v.X(x), v.Y(y)) : ctx.moveTo(v.X(x), v.Y(y)))); ctx.stroke(); };
    if (MAP.oneway && MAP.oneway.path) {       // one-way loop: dashed line + arrows in the driving direction
      const P = MAP.oneway.path;
      ctx.strokeStyle = '#2aa77788'; ctx.lineWidth = 1.2; ctx.setLineDash([5, 4]); line(P.concat([P[0]])); ctx.setLineDash([]);
      ctx.fillStyle = '#2aa777aa';
      for (let k = 10; k < P.length; k += 22) {
        const [x, y, a] = P[k]; const X = v.X(x), Y = v.Y(y), c = Math.cos(a), sn = -Math.sin(a), L = 7;
        ctx.beginPath(); ctx.moveTo(X + c * L, Y + sn * L); ctx.lineTo(X - c * L / 2 - sn * L / 2, Y - sn * L / 2 + c * L / 2);
        ctx.lineTo(X - c * L / 2 + sn * L / 2, Y - sn * L / 2 - c * L / 2); ctx.closePath(); ctx.fill();
      }
      // 양보존 길: lower aisle -> 양보존 -> upper aisle (red dotted)
      Object.values(MAP.oneway.yield || {}).forEach((y) => {
        ctx.strokeStyle = '#d9333388'; ctx.setLineDash([2, 4]); line(y.in.concat(y.out)); ctx.setLineDash([]);
      });
    }
    ctx.lineWidth = 1;
    Object.values(MAP.exits || {}).forEach((e) => {
      ctx.strokeStyle = '#8592a655'; ctx.setLineDash([]); if (e.inner) line(e.inner);
      ctx.strokeStyle = '#8592a644'; ctx.setLineDash([4, 4]);
      if (e.outer_a) line(e.outer_a); if (e.outer_b) line(e.outer_b);
    });
    ctx.setLineDash([]);
  }
  // give-way pockets (교통 정리): one place, entered from either aisle (yield_mid / yield_mid_hi);
  // grey dashed, filled in the colour of the robot using or heading for it
  const ep = s.fleet.traffic && s.fleet.traffic.episode;
  const pockets = {};
  Object.entries(MAP.yield || {}).forEach(([n, y]) => {
    const g = pockets[y.table] || (pockets[y.table] = { names: [], rect: y.rect.slice() });
    g.names.push(n);
    g.rect = [Math.min(g.rect[0], y.rect[0]), Math.min(g.rect[1], y.rect[1]), Math.max(g.rect[2], y.rect[2]), Math.max(g.rect[3], y.rect[3])];
  });
  Object.entries(pockets).forEach(([label, g]) => {
    const [x0, y0, x1, y1] = g.rect;
    const user = ep && g.names.includes(ep.spot) ? s.robots.find((r) => r.id === ep.yield) : null;
    const col = user ? user.color : '#8592a6';
    ctx.fillStyle = col + (user ? '40' : '1a'); ctx.strokeStyle = col + 'cc'; ctx.lineWidth = 1; ctx.setLineDash([3, 3]);
    ctx.fillRect(v.X(x0), v.Y(y1), (x1 - x0) * v.k, (y1 - y0) * v.k);
    ctx.strokeRect(v.X(x0), v.Y(y1), (x1 - x0) * v.k, (y1 - y0) * v.k);
    ctx.setLineDash([]);
    ctx.save(); ctx.fillStyle = col; ctx.font = '600 10px system-ui';
    ctx.translate(v.X(x1) + 3, v.Y((y0 + y1) / 2)); ctx.rotate(Math.PI / 2); ctx.textAlign = 'center';
    ctx.fillText(user ? '양보 중 · ' + user.name : '양보 (' + label + ')', 0, 0); ctx.restore();
  });
  ctx.font = '700 13px system-ui'; ctx.textAlign = 'center'; ctx.textBaseline = 'middle';
  MAP.tables.forEach((t) => { ctx.fillStyle = '#0d1118'; ctx.fillText(t.name, v.X(t.x), v.Y(t.y)); });
  ctx.textAlign = 'left'; ctx.textBaseline = 'alphabetic';
  if (layers.poses) {
    ctx.font = '10px system-ui';
    Object.entries(MAP.poses).forEach(([n, p]) => {
      ctx.fillStyle = '#8592a6'; ctx.beginPath(); ctx.arc(v.X(p.x), v.Y(p.y), 2.5, 0, 7); ctx.fill();
      ctx.fillText(n.replace('serve_', ''), v.X(p.x) + 4, v.Y(p.y) - 4);
    });
  }
  s.robots.forEach((r) => drawRobotLayers(ctx, v, r, 'under'));
  s.robots.forEach((r) => drawRobotLayers(ctx, v, r, 'over'));
}
function poly(ctx, v, pose, pts) {
  const c = Math.cos(pose[2]), sn = Math.sin(pose[2]);
  ctx.beginPath();
  pts.forEach(([x, y], i) => {
    const wx = pose[0] + c * x - sn * y, wy = pose[1] + sn * x + c * y;
    i ? ctx.lineTo(v.X(wx), v.Y(wy)) : ctx.moveTo(v.X(wx), v.Y(wy));
  });
  ctx.closePath();
}
function drawRobotLayers(ctx, v, r, pass) {
  const m = r.monitor, col = r.color || '#2f80ed';
  const pose = m.pose;
  const fp = MAP.footprint || [[0.04, 0.077], [0.04, -0.077], [-0.2, -0.077], [-0.2, 0.077]];
  if (pass === 'under') {
    if (layers.trail && m.trail && m.trail.length > 1) {
      ctx.strokeStyle = col + '66'; ctx.lineWidth = 1.5; ctx.setLineDash([]); ctx.beginPath();
      m.trail.forEach(([x, y], i) => (i ? ctx.lineTo(v.X(x), v.Y(y)) : ctx.moveTo(v.X(x), v.Y(y)))); ctx.stroke();
    }
    if (layers.scan && m.scan_pts) {
      ctx.fillStyle = col + 'cc';
      m.scan_pts.forEach(([x, y]) => ctx.fillRect(v.X(x) - 1, v.Y(y) - 1, 2, 2));
    }
    const active = m.nav.state === 'navigating';
    // serving tour: the rest of the tour (U-turn legs included); otherwise the Nav2 plan
    const path = m.route && m.route.length > 1 ? m.route : active && m.plan && m.plan.length > 1 ? m.plan : null;
    if (layers.plan && path) {
      ctx.strokeStyle = col; ctx.lineWidth = 2.5; ctx.setLineDash([7, 5]); ctx.beginPath();
      path.forEach(([x, y], i) => (i ? ctx.lineTo(v.X(x), v.Y(y)) : ctx.moveTo(v.X(x), v.Y(y)))); ctx.stroke();
      ctx.setLineDash([]);
    }
    const g = m.nav.goal;
    if (g && (active || m.nav.state === 'succeeded')) {
      ctx.strokeStyle = col; ctx.lineWidth = 2; ctx.beginPath(); ctx.arc(v.X(g[0]), v.Y(g[1]), 7, 0, 7); ctx.stroke();
      ctx.beginPath(); ctx.moveTo(v.X(g[0]), v.Y(g[1]));
      ctx.lineTo(v.X(g[0] + 0.1 * Math.cos(g[2])), v.Y(g[1] + 0.1 * Math.sin(g[2]))); ctx.stroke();
    }
    return;
  }
  // ground-truth ghost (sim) when the drawn pose is an estimate
  if (layers.gt && r.gt && pose && pose[3] !== 'ground_truth' && r.topics.ground_truth.age !== null && r.topics.ground_truth.age < 1.5) {
    ctx.strokeStyle = col + 'aa'; ctx.lineWidth = 1.2; ctx.setLineDash([3, 3]);
    poly(ctx, v, r.gt, fp); ctx.stroke(); ctx.setLineDash([]);
  }
  if (!pose) return;
  poly(ctx, v, pose, fp);
  ctx.fillStyle = col + (r.alive ? '55' : '22'); ctx.fill();
  ctx.strokeStyle = col; ctx.lineWidth = 2; ctx.stroke();
  // heading
  ctx.beginPath(); ctx.moveTo(v.X(pose[0]), v.Y(pose[1]));
  ctx.lineTo(v.X(pose[0] + 0.13 * Math.cos(pose[2])), v.Y(pose[1] + 0.13 * Math.sin(pose[2])));
  ctx.lineWidth = 2.5; ctx.stroke();
  ctx.fillStyle = '#fff'; ctx.beginPath(); ctx.arc(v.X(pose[0]), v.Y(pose[1]), 3, 0, 7); ctx.fill();
  // label
  ctx.font = '700 12px system-ui';
  const label = r.name + (r.alive ? '' : ' (끊김)');
  const tw = ctx.measureText(label).width;
  const lx = v.X(pose[0]) - tw / 2 - 6, ly = v.Y(pose[1]) - 34;
  ctx.fillStyle = col; ctx.beginPath(); ctx.roundRect(lx, ly, tw + 12, 18, 6); ctx.fill();
  ctx.fillStyle = '#fff'; ctx.fillText(label, lx + 6, ly + 13);
}
$('map').addEventListener('mousemove', (e) => {
  if (!MAP) return;
  const rect = $('map').getBoundingClientRect();
  const [x, y] = mapView().inv(e.clientX - rect.left, e.clientY - rect.top);
  $('map-coord').textContent = `x ${x.toFixed(3)}  y ${y.toFixed(3)} m`;
});
$('map').addEventListener('mouseleave', () => { $('map-coord').textContent = ''; });

$('mon-side').addEventListener('click', (e) => {
  const b = e.target.closest('button'); if (!b) return;
  if (b.dataset.go) {
    const [rid, target] = b.dataset.go.split('|');
    act(b, () => api('/api/nav/goto', { robot: rid, target }), `${robotName(rid)} → 픽업존`);
  }
  if (b.dataset.navcancel) act(b, () => api('/api/nav/cancel', { robot: b.dataset.navcancel }), `${robotName(b.dataset.navcancel)} 이동 취소`);
});
// 상부 카메라: rebuilt only when the list / states change; streams only while 관제 is open
let ohcSig = '';
document.addEventListener('change', (e) => { if (e.target && (e.target.id === 'ohc-markers' || e.target.id === 'ohc-layout')) updateMonitorStreams(); });
function renderOverhead(s) {
  const cams = (s.fleet && s.fleet.overhead) || [];
  $('ohc-card').hidden = !cams.length;
  const sig = cams.map((c) => `${c.id}:${c.state}`).join('|');
  if (sig !== ohcSig) {
    ohcSig = sig;
    $('ohc-grid').innerHTML = cams.map((c) => `<div class="ohc-cam">
      <div class="bar"><b>${esc(c.name)}</b><span class="tag">${esc(c.area || '')}</span>
        <span class="ohc-st ${c.state === 'ok' ? 'ok' : 'bad'}">${c.state === 'ok' ? '연결됨' : c.state === 'missing' ? '연결 안 됨' : '오류'}</span>
        <span class="muted small" id="ohc-info-${c.id}"></span></div>
      ${c.state === 'ok' ? `<img data-ohc="${c.id}" alt="${esc(c.name)}">` : `<div class="none">${esc(c.error || '')}</div>`}
      ${c.aruco ? `<div class="mk small" id="ohc-mk-${c.id}"></div>` : ''}
    </div>`).join('');
  }
  cams.forEach((c) => {
    const el = $(`ohc-info-${c.id}`);
    if (el) el.textContent = c.state === 'ok' ? `${c.res ? c.res.join('×') : ''} · ${c.fps} fps` : '';
    const mk = $(`ohc-mk-${c.id}`);
    if (mk) mk.innerHTML = !c.aruco ? '' : (c.markers && c.markers.length
      ? `마커 ${c.markers.length}개: ` + c.markers.map((m) => `<span class="tag">${m.id}${m.label ? ' ' + esc(m.label) : ''}</span>`).join(' ')
      : '마커 안 보임');
  });
  updateMonitorStreams();
}
function updateMonitorStreams() {
  const on = currentPage() === 'monitor';
  document.querySelectorAll('[data-ohc]').forEach((img) => {
    const mk = ($('ohc-markers') && $('ohc-markers').checked ? '&markers=1' : '')
      + ($('ohc-layout') && $('ohc-layout').checked ? '&layout=1' : '');
    const want = on ? `/api/overhead/stream?id=${encodeURIComponent(img.dataset.ohc)}&w=960${mk}` : '';
    if (img.dataset.src !== want) { img.dataset.src = want; if (want) img.src = want; else img.removeAttribute('src'); }
  });
  // a robot camera stream only while that robot publishes images: every open MJPEG holds one of the
  // browser's 6 connections to this host, and with two dashboard tabs idle streams starved the map
  const live = (id) => { const r = S && S.robots.find((x) => x.id === id); const a = r && r.topics.camera.age; return a !== null && a !== undefined && a < 1.5; };
  document.querySelectorAll('[data-mcam]').forEach((img) => {
    const want = on && live(img.dataset.mcam) ? `/api/camera/stream?robot=${encodeURIComponent(img.dataset.mcam)}&w=360` : '';
    if (img.dataset.src !== want) { img.dataset.src = want; if (want) img.src = want; else img.removeAttribute('src'); }
  });
}
let monSig = '';
function renderMonitor(s) {
  drawMap(s);
  renderOverhead(s);
  // strip: one line per robot + robot-to-robot distance
  const items = s.robots.map((r) => {
    const n = r.monitor.nav;
    const st = r.alive ? n.state : 'offline';
    const extra = n.state === 'navigating' && n.distance !== null ? ` · 남은 <b>${fmt(n.distance, 2)} m</b>${n.eta ? ` · 약 <b>${fmt(n.eta, 0)} s</b>` : ''}` : '';
    return `<div class="item" style="--c:${r.color}"><b>${esc(r.name)}</b>
      <span class="navst ${r.alive ? n.state : 'aborted'}">${r.alive ? NAV_LABEL[n.state] || n.state : '연결 안 됨'}</span>${extra}</div>`;
  });
  const tr = s.fleet.traffic;
  if (tr && tr.available) {
    const last = tr.events.length ? tr.events[tr.events.length - 1] : null;
    items.push(`<div class="item traffic ${tr.episode ? 'warn' : ''}"><label><input type="checkbox" id="traffic-on" ${tr.enabled ? 'checked' : ''}> 교통 정리</label>
      ${tr.episode ? `<b>양보 중</b> · ${esc(robotName(tr.episode.yield))} → ${tr.episode.spot ? esc(tr.episode.spot.replace('yield_', '')) + ' 옆' : '제자리'}` : last ? `<span class="muted small">${esc(last.t)} ${esc(last.text)}</span>` : ''}</div>`);
  }
  const d = s.fleet.min_distance;
  if (d !== null && d !== undefined) {
    const cls = d < NEAR_BAD ? 'bad' : d < NEAR_WARN ? 'warn' : '';
    items.push(`<div class="item ${cls}">두 로봇 거리 <b>${fmt(d, 2)} m</b>${cls === 'bad' ? ' — 너무 가까움' : cls === 'warn' ? ' — 가까움' : ''}</div>`);
  }
  $('mon-strip').innerHTML = items.join('');

  // side cards: rebuild skeleton only when robots change (keeps camera streams alive)
  const sig = s.robots.map((r) => r.id).join(',');
  if (sig !== monSig) {
    monSig = sig;
    $('mon-side').innerHTML = s.robots.map((r) => `<div class="card mon-robot robot-card" style="--c:${r.color}" id="mon-${r.id}">
      <div class="info"><h2><span class="dot" data-m="dot"></span>${esc(r.name)} <span class="tag">domain ${r.domain_id}</span></h2>
      <div class="nav" data-m="nav"></div>
      <div class="row cmds"><button class="primary" data-go="${r.id}|pickup" title="가까운 빈 픽업존 (팔 아래)">픽업존으로</button>
        <button class="ghost" data-navcancel="${r.id}">취소</button></div>
      <dl class="kv" data-m="kv"></dl>
      <div class="task" data-m="task"></div></div>
      <div class="cam"><img data-mcam="${r.id}" alt=""><span data-m="nocam">영상 없음</span></div></div>`).join('');
    updateMonitorStreams();
  }
  s.robots.forEach((r) => {
    const card = $('mon-' + r.id); if (!card) return;
    const q = (k) => card.querySelector(`[data-m="${k}"]`);
    const m = r.monitor, n = m.nav, p = m.pose;
    q('dot').className = 'dot ' + robotStatus(r)[0];
    const tgt = n.target_label && ['navigating', 'canceling', 'succeeded'].includes(n.state) ? ` → ${esc(n.target_label)}` : '';
    q('nav').innerHTML = `<span class="navst ${n.state}">${NAV_LABEL[n.state] || n.state}${tgt}</span>
      ${n.state === 'navigating' ? `<span class="muted small">남은 ${fmt(n.distance, 2)} m · ${fmt(n.eta, 0)} s · 복구 ${n.recoveries}회</span>` : `<span class="muted small">${new Date(n.since * 1000).toLocaleTimeString()}부터</span>`}`;
    const le = m.loc_error;
    q('kv').innerHTML = `
      <dt>위치</dt><dd>${p ? `${fmt(p[0], 3)}, ${fmt(p[1], 3)} m · ${fmt(deg(p[2]), 0)}°` : '—'}</dd>
      <dt>기준</dt><dd>${p ? SRC_LABEL[p[3]] : '—'}${m.amcl ? ` · σ ${fmt(m.amcl.std * 100, 1)} cm` : ''}</dd>
      ${le ? `<dt>추정 오차</dt><dd class="${le.pos < 0.05 ? 'err-ok' : le.pos < 0.1 ? 'err-mid' : 'err-bad'}">${fmt(le.pos * 1000, 0)} mm · ${fmt(deg(le.yaw), 1)}°</dd>` : ''}
      <dt>속도</dt><dd>${fmt(r.odom_twist[0], 2)} m/s · ${fmt(r.odom_twist[1], 2)} rad/s</dd>
      <dt>명령</dt><dd>${fmt(m.cmd[0], 2)} m/s · ${fmt(m.cmd[1], 2)} rad/s</dd>
      <dt>배터리</dt><dd>${r.battery !== null ? fmt(r.battery, 2) + ' V' : '—'}</dd>
      <dt>최근접 장애물</dt><dd>${r.scan && r.scan.min !== null ? fmt(r.scan.min, 2) + ' m' : '—'}</dd>
      <dt>충돌 감시</dt><dd>${m.collision ? `<span class="${m.collision.action ? 'err-bad' : 'err-ok'}">${COLL_LABEL[m.collision.action] || m.collision.action}</span> <span class="muted small">개입 ${m.collision.count}회</span>` : '—'}</dd>`;
    const tour = r.procs.serve_tour;
    const t = r.traffic;
    const tt = !t ? '' : t.role === 'yield'
      ? (t.mode === 'pocket' ? `양보: 양보 자리(${t.table}) — ${{ to_pocket: '들어가는 중', parked: `${t.with} 지나가길 기다림`, backing: '후진해 나오는 중' }[t.phase] || t.phase}`
                             : `양보: 제자리에서 ${t.with} 지나가길 기다림`)
      : t.role === 'pause' ? `잠시 멈춤: ${t.with}이(가) 양보 자리로 들어가는 중` : `${t.with}이(가) 비켜 줌 — 지나가는 중`;
    q('task').innerHTML = (tt ? `<div class="traffic-note">${esc(tt)}</div>` : '')
      + esc(tour && tour.state === 'running' ? '서빙 투어: ' + (tour.last || '') : tour ? `서빙 투어 ${ST_LABEL[tour.state] || tour.state}` : '진행 중인 작업 없음');
    q('nocam').hidden = r.topics.camera.age !== null && r.topics.camera.age < 1.5;
    if (!q('nocam').hidden !== !!card.querySelector('[data-mcam]').getAttribute('src')) updateMonitorStreams();   // camera came / went
  });
}

// ------------------------------------------------------------------ 명령 (command)
const cmdSel = {};               // robot -> tables in the order they were picked
const cmdSpeed = {};             // robot -> 'slow' | 'normal'
const SPEEDS = { slow: [0.06, 0.5], normal: [0.12, 1.0] };     // m/s, rad/s (server caps 0.15 / 1.2)
let cmdSig = '';
function tableNames() { return MAP ? MAP.tables.map((t) => t.name).sort() : ['T1', 'T2', 'T3', 'T4', 'T5']; }
function cmdStops(r) {      // the tour ends in the free pickup zone on the side it comes out on
  return (cmdSel[r.id] || []).map((t) => 'serve_' + t).concat(['pickup']);
}
// ------------------------------------------------------------------ 서빙 운영 (drink-triggered service)
const SVC_STATE = { idle: ['픽업존 대기', ''], waiting_cross: ['건너편 픽업존 빌 때까지', 'warn'], to_table: ['테이블로', 'ok'],
  at_table: ['음료 가져가길 기다림', 'warn'], returning: ['돌아오는 중', 'ok'], waiting_zone: ['픽업존 빌 때까지', 'warn'],
  moving: ['픽업존 옮김', 'ok'], queued: ['대기존 (픽업존 빌 때까지)', ''], failed: ['실패', 'bad'] };
let svcSig = '';
function renderService(s) {
  const v = s.fleet.service; if (!v) return;
  const sig = JSON.stringify([s.robots.map((r) => r.id), v.tables]);
  if (sig !== svcSig) {
    svcSig = sig;
    $('svc-robots').innerHTML = s.robots.map((r) => `<div class="svc-robot" style="--c:${r.color}" id="svc-${r.id}">
      <div class="row"><b style="color:${r.color}">${esc(r.name)}</b> <span class="tag" data-c="st"></span> <span class="muted small" data-c="where"></span>
        <span style="margin-left:auto"></span><button class="ghost tiny" data-sstart="${r.id}">시작</button><button class="ghost tiny" data-sstop="${r.id}">정지</button><button class="primary tiny" data-shome="${r.id}" title="자기 픽업 자리로 돌아감 (서빙 운영을 다시 켬, 음료를 싣고 가는 중에는 안 됨)">픽업존으로</button></div>
      <div class="svc-sim" data-c="sim"><span class="muted small">${v.free ? '음료 올림 →' : '시뮬 · 음료 올림 →'}</span>
        ${v.tables.map((t) => `<button class="primary tiny" data-sload="${r.id}" data-table="${t}">${t}</button>`).join('')}
        <button class="ghost tiny" data-staken="${r.id}" style="margin-left:auto">음료 가져감</button></div>
      <div class="row"><span class="muted small">상부 카메라 위치</span> <span class="muted small" data-c="loc"></span>
        <span style="margin-left:auto"></span><button class="ghost tiny" data-lapply="${r.id}" title="로봇 위 마커로 실제 위치를 읽어 Nav2(AMCL)에 넣음">위치 잡기</button><button class="ghost tiny" data-lcal="${r.id}" title="Nav2 위치가 맞을 때(픽업 자리에 놓고 막 시작했을 때 · 서빙 뒤) 누름 — 누를 때마다 맞춤이 좋아짐">마커 맞추기</button></div>
      <div class="row" data-c="fail" hidden><span class="muted small">실패 — 스스로 복구해 다시 시도 중</span>
        <button class="primary tiny" data-sretry="${r.id}" style="margin-left:auto">지금 다시 시도</button></div></div>`).join('');
  }
  let busy = 0;
  s.robots.forEach((r) => {
    const el = $('svc-' + r.id); if (!el) return;
    const st = v.robots[r.id] || {};
    const q = (c) => el.querySelector(`[data-c="${c}"]`);
    const [lbl, cls] = st.state ? (SVC_STATE[st.state] || [st.state, '']) : [st.running ? '시작 중' : '꺼짐', ''];
    const lo = (s.fleet.locate || {})[r.id];
    if (lo) {
      const deg = (a) => Math.round(a * 180 / Math.PI);
      q('loc').textContent = lo.marker == null ? 'robots.yaml에 marker 없음'
        : !lo.calibrated ? `마커 ${lo.marker}번 · 맞추기 전` + (lo.seen ? '' : ' · 안 보임')
        : lo.seen ? `마커 ${lo.marker}번 (${lo.seen[0].toFixed(2)}, ${lo.seen[1].toFixed(2)}) ${deg(lo.seen[2])}° · 맞춤 ${lo.cal.n}개` + (lo.off ? ` · Nav2와 ${Math.round(lo.off[0] * 100)} cm ${Math.round(lo.off[1])}°` : '')
        : `마커 ${lo.marker}번 안 보임`;
    }
    q('st').textContent = lbl; q('st').className = 'tag ' + cls;
    if (st.state && st.state !== 'idle') busy += 1;
    const zname = (z) => (z === 'wait_1' ? '대기존' : z === 'yield_1' ? '양보존' : v.oneway && z === 'pickup_1' ? '픽업존' : (z || '').replace('pickup_', '픽업 '));
    let where = [st.table, zname(st.zone)].filter(Boolean).join(' · ');
    if (st.state === 'at_table' && st.until) where += ` · ${Math.max(0, st.until - Date.now() / 1000).toFixed(0)} s 남음`;
    if (st.note) where += ` · ${st.note}`;
    q('where').textContent = where;
    const sim = r.topics.ground_truth && r.topics.ground_truth.age !== null && r.topics.ground_truth.age < 1.5;
    q('sim').hidden = !sim && !v.free;          // free cafe: real robots too (one drink each, no arm yet — 2026-12-26)
    el.querySelectorAll('[data-sload]').forEach((b) => {
      b.disabled = st.state !== 'idle';
      const cross = !!st.zone && !((v.own || {})[st.zone] || []).includes(b.dataset.table);
      b.hidden = cross && !v.free;             // own aisle only (loops); free driving: any table
      b.title = '';
    });
    el.querySelector('[data-staken]').disabled = st.state !== 'at_table';
    q('fail').hidden = st.state !== 'failed';
    el.querySelector('[data-sstart]').disabled = !!st.running;
    el.querySelector('[data-sstop]').disabled = !st.running;
  });
  const on = s.robots.filter((r) => (v.robots[r.id] || {}).running).length;
  $('svc-count').textContent = on ? `운영 ${on}대${busy ? ` · 서빙 ${busy}` : ''}` : '꺼짐';
  $('svc-start').disabled = on === s.robots.length;
  $('svc-stop').disabled = on === 0;
  const name = (rid) => { const r = s.robots.find((x) => x.id === rid); return r ? `<span style="color:${r.color}">${esc(r.name)}</span>` : '—'; };
  const t = (x) => (x ? new Date(x * 1000).toLocaleTimeString() : '');
  const d = (a, b) => (a && b ? fmt(b - a, 0) + ' s' : '');
  const rows = v.trips.slice().reverse();
  const done = v.trips.filter((x) => x.result === 'done');
  const avg = done.length ? done.reduce((a, x) => a + (x.end - x.start), 0) / done.length : null;
  $('svc-sum').textContent = v.trips.length ? `완료 ${done.length} · 실패 ${v.trips.filter((x) => x.result === 'failed').length}${avg !== null ? ` · 평균 ${fmt(avg, 0)} s` : ''}` : '';
  renderServiceStats(s, v);
  $('svc-table').innerHTML = '<tr><th>출발</th><th>로봇</th><th>테이블</th><th>가는 시간</th><th>테이블에서</th><th>음료</th><th>돌아온 시간</th><th>결과</th></tr>'
    + (rows.length ? rows.map((x) => `<tr><td>${t(x.start)}</td><td>${name(x.robot)}</td><td><b>${esc(x.table || '')}</b></td>
      <td>${d(x.start, x.arrive)}</td><td>${d(x.arrive, x.leave)}</td><td>${x.taken === null || x.taken === undefined ? '' : x.taken ? '가져감' : '60 s 지남'}</td>
      <td>${d(x.leave, x.end)}</td><td><span class="tag ${x.result === 'done' ? 'ok' : x.result === 'failed' ? 'bad' : 'warn'}">${{ done: '완료', failed: '실패', serving: '진행 중' }[x.result] || x.result}</span>${x.note ? ` <span class="muted small">${esc(x.note)}</span>` : ''}</td></tr>`).join('')
      : '<tr><td colspan="8" class="muted">기록 없음</td></tr>');
}
function renderServiceStats(s, v) {
  const st = v.stats; if (!st) return;
  const sec = (x) => (x === null || x === undefined ? '—' : fmt(x, 0) + ' s');
  const pct = (x) => (x === null || x === undefined ? '—' : Math.round(x * 100) + '%');
  const rname = (rid) => { const r = s.robots.find((x) => x.id === rid); return r ? `<span style="color:${r.color}">${esc(r.name)}</span>` : rid; };
  const rows = [['오늘', st.today], ['전체', st.all]]
    .concat(Object.entries(st.tables).map(([t, x]) => [`<b>${esc(t)}</b>`, x]))
    .concat(Object.entries(st.robots).map(([r, x]) => [rname(r), x]));
  $('svc-stats').innerHTML = '<tr><th></th><th>서빙</th><th>완료</th><th>실패</th><th>가는 시간</th><th>테이블에서</th><th>돌아온 시간</th><th>한 번 전체</th><th>음료 가져감</th></tr>'
    + rows.map(([k, x]) => `<tr><td>${k}</td><td>${x.trips}</td><td>${x.done}</td><td>${x.failed ? `<span class="err-bad">${x.failed}</span>` : 0}</td>
      <td>${sec(x.avg_go)}</td><td>${sec(x.avg_wait)}</td><td>${sec(x.avg_back)}</td><td>${sec(x.avg_total)}</td><td>${pct(x.taken_rate)}</td></tr>`).join('');
}
$('svc-card').addEventListener('click', (e) => {
  const b = e.target.closest('button'); if (!b) return;
  if (b.id === 'svc-start') act(b, () => api('/api/service', { action: 'start' }), '두 대 서빙 운영 시작');
  if (b.id === 'svc-stop') act(b, () => api('/api/service', { action: 'stop' }), '서빙 운영 정지');
  if (b.id === 'svc-clear') act(b, () => api('/api/service', { action: 'clear' }), '끝난 기록 지움');
  if (b.id === 'svc-reset') act(b, () => api('/api/service', { action: 'reset_stats' }), '서빙 통계 초기화 (저장된 기록 모두 지움)');
  if (b.dataset.sstart) act(b, () => api('/api/service', { action: 'start', robot: b.dataset.sstart }), '서빙 운영 시작');
  if (b.dataset.sstop) act(b, () => api('/api/service', { action: 'stop', robot: b.dataset.sstop }), '서빙 운영 정지');
  if (b.dataset.sload) act(b, () => api('/api/service', { action: 'loaded', robot: b.dataset.sload, table: b.dataset.table }), `음료 올림: ${b.dataset.table} → 출발`);
  if (b.dataset.shome) act(b, () => api('/api/service', { action: 'home', robot: b.dataset.shome }), '픽업존으로');
  if (b.dataset.sretry) act(b, () => api('/api/service', { action: 'retry', robot: b.dataset.sretry }), '복구 · 다시 시도');
  if (b.id === 'svc-home') act(b, () => api('/api/service', { action: 'home' }), '두 대 픽업존으로');
  if (b.id === 'svc-locate') act(b, () => api('/api/locate', { action: 'apply' }), '두 대 위치 잡기 (상부 카메라)');
  if (b.dataset.lapply) act(b, () => api('/api/locate', { action: 'apply', robot: b.dataset.lapply }), '위치 잡기 (상부 카메라)');
  if (b.dataset.lcal) act(b, () => api('/api/locate', { action: 'calibrate', robot: b.dataset.lcal }), '마커 맞추기 (지금 Nav2 위치가 맞다고 봄)');
  if (b.dataset.staken) act(b, () => api('/api/service', { action: 'taken', robot: b.dataset.staken }), '음료 가져감 → 돌아옴');
});

function renderCommand(s) {
  renderService(s);
  const sig = JSON.stringify([s.robots.map((r) => r.id), !!MAP]);
  if (sig !== cmdSig) {
    cmdSig = sig;
    $('cmd-robots').innerHTML = s.robots.map((r) => `<div class="card robot-card cmd-card" style="--c:${r.color}" id="cmd-${r.id}">
      <h2><span class="dot" data-c="dot"></span>${esc(r.name)} <span class="tag">ROS_DOMAIN_ID ${r.domain_id}</span>
        <button class="ghost tiny" data-cestop="${r.id}" style="margin-left:auto">이 로봇 정지</button></h2>
      <div class="nav" data-c="nav"></div>
      <h4>서빙 지시</h4>
      <div class="tables">${tableNames().map((t) => `<button data-ctable="${r.id}|${t}">${t}<span class="ord"></span></button>`).join('')}</div>
      <div class="order" data-c="order"></div>
      <div class="row">
        <span class="muted small">${s.fleet.service && s.fleet.service.free ? '끝나면 자기 픽업존' : '끝나면 픽업존 (나온 쪽 빈 곳)'}</span>
        <button class="ghost" data-cclear="${r.id}">선택 지우기</button>
        <button class="primary" data-cserve="${r.id}">서빙 시작</button>
        <button data-ctourstop="${r.id}">투어 정지</button></div>
      <div class="tour" data-c="tour"></div>
      <h4>이동</h4>
      <div class="row"><button class="primary" data-go="${r.id}|pickup" title="가까운 빈 픽업존 (팔 아래)">픽업존으로</button>
        <button class="ghost" data-navcancel="${r.id}">목표 취소</button></div>
      <h4>수동 조종 <span class="muted small">누르고 있는 동안만</span></h4>
      <div class="teleop">
        <div class="pad">
          <span></span><button data-tp="${r.id}|1|0" title="앞으로">▲</button><span></span>
          <button data-tp="${r.id}|0|1" title="왼쪽으로 회전">⟲</button><button class="stopkey" data-tpstop="${r.id}">정지</button><button data-tp="${r.id}|0|-1" title="오른쪽으로 회전">⟳</button>
          <span></span><button data-tp="${r.id}|-1|0" title="뒤로">▼</button><span></span></div>
        <div class="tv"><label>속도 <select data-cspeed="${r.id}"><option value="slow">느리게 0.06 m/s · 0.5 rad/s</option><option value="normal">보통 0.12 m/s · 1.0 rad/s</option></select></label>
          <span data-c="cmdvel"></span><span class="muted">트레이가 뒤에 있어 후진 때 뒤가 안 보임 — 천천히</span></div></div></div>`).join('');
    s.robots.forEach((r) => {
      const c = $('cmd-' + r.id);
      c.querySelector('[data-cspeed]').value = cmdSpeed[r.id] || 'slow';
    });
  }
  s.robots.forEach((r) => {
    const card = $('cmd-' + r.id); if (!card) return;
    const q = (k) => card.querySelector(`[data-c="${k}"]`);
    const n = r.monitor.nav;
    q('dot').className = 'dot ' + robotStatus(r)[0];
    const tgt = n.target_label && ['navigating', 'canceling', 'succeeded'].includes(n.state) ? ` → ${esc(n.target_label)}` : '';
    q('nav').innerHTML = `<span class="navst ${r.alive ? n.state : 'aborted'}">${r.alive ? (NAV_LABEL[n.state] || n.state) + tgt : '연결 안 됨'}</span>
      ${n.state === 'navigating' ? `<span class="muted small">남은 ${fmt(n.distance, 2)} m · ${fmt(n.eta, 0)} s</span>` : ''}
      ${r.traffic ? '<span class="traffic-note small">교통 정리 중</span>' : ''}`;
    const sel = cmdSel[r.id] || [];
    card.querySelectorAll('[data-ctable]').forEach((b) => {
      const i = sel.indexOf(b.dataset.ctable.split('|')[1]);
      b.classList.toggle('on', i >= 0);
      b.querySelector('.ord').textContent = i >= 0 ? i + 1 : '';
    });
    const names = { pickup: '픽업존' };
    const tour = r.procs.serve_tour;
    const running = tour && (tour.state === 'running' || tour.state === 'stopping');
    const v = s.fleet.service || {};
    if (v.free) {                                // one drink: table -> 받음 (camera / button) or 60 s -> own pickup spot
      const st = (v.robots || {})[r.id] || {};
      q('order').textContent = sel.length ? `${sel[0]} 음료 → 받으면(상부 카메라 · 버튼) 또는 60 s 뒤 자기 픽업존` : '테이블 하나를 고르세요 (한 대에 음료 하나)';
      card.querySelector('[data-cserve]').disabled = !sel.length || (st.state && st.state !== 'idle');
      card.querySelector('[data-ctourstop]').disabled = !st.running;
      card.querySelector('[data-ctourstop]').textContent = '운영 정지';
      const [lbl] = st.state ? (SVC_STATE[st.state] || [st.state]) : [st.running ? '시작 중' : '꺼짐'];
      q('tour').textContent = `서빙 운영 ${lbl}${st.table ? ' · ' + st.table : ''}${st.note ? ' · ' + st.note : ''}`;
    } else {
      q('order').textContent = sel.length ? cmdStops(r).map((x) => names[x] || x.replace('serve_', '')).join(' → ') : '테이블을 누른 순서대로 들릅니다';
      card.querySelector('[data-cserve]').disabled = running || !sel.length;
      card.querySelector('[data-ctourstop]').disabled = !running;
      card.querySelector('[data-ctourstop]').textContent = '투어 정지';
      q('tour').textContent = tour ? `서빙 투어 ${ST_LABEL[tour.state] || tour.state}${tour.last ? ' · ' + tour.last : ''}` : '서빙 투어 없음';
    }
    q('cmdvel').textContent = `명령 ${fmt(r.monitor.cmd[0], 2)} m/s · ${fmt(r.monitor.cmd[1], 2)} rad/s`;
  });
}
$('cmd-robots').addEventListener('change', (e) => {
  const t = e.target;
  if (t.dataset.cspeed) cmdSpeed[t.dataset.cspeed] = t.value;
  if (S) renderCommand(S);
});
$('cmd-robots').addEventListener('click', (e) => {
  const b = e.target.closest('button'); if (!b) return;
  const d = b.dataset;
  const free = S && S.fleet.service && S.fleet.service.free;
  if (d.ctable) {
    const [rid, t] = d.ctable.split('|');
    const sel = cmdSel[rid] = cmdSel[rid] || [];
    const i = sel.indexOf(t);
    if (free) cmdSel[rid] = i >= 0 ? [] : [t];   // free cafe: one drink per robot -> one table
    else if (i >= 0) sel.splice(i, 1); else sel.push(t);
  }
  if (d.cserve && free) {                        // 서빙 운영: start it if needed, then put the drink on (음료 올림)
    const rid = d.cserve, table = (cmdSel[rid] || [])[0];
    act(b, () => serveOne(rid, table), `${robotName(rid)} → ${table} 출발`).then((res) => { if (res) cmdSel[rid] = []; });
    if (S) renderCommand(S);
    return;
  }
  if (d.ctourstop && free) {
    act(b, () => api('/api/service', { action: 'stop', robot: d.ctourstop }), `${robotName(d.ctourstop)} 서빙 운영 정지`);
    return;
  }
  if (d.cclear) cmdSel[d.cclear] = [];
  if (d.cserve) {
    const r = S.robots.find((x) => x.id === d.cserve);
    const stops = cmdStops(r);
    act(b, () => api('/api/proc/start', { robot: r.id, item: 'serve_tour', options: { stops: stops.join(' ') } }),
      `${r.name} 서빙 시작: ${(cmdSel[r.id] || []).join(' → ')}`).then((res) => { if (res) cmdSel[r.id] = []; });
  }
  if (d.ctourstop) act(b, () => api('/api/proc/stop', { robot: d.ctourstop, item: 'serve_tour' }), `${robotName(d.ctourstop)} 서빙 투어 정지`);
  if (d.go) {
    const [rid, target] = d.go.split('|');
    act(b, () => api('/api/nav/goto', { robot: rid, target }), `${robotName(rid)} → 픽업존`);
  }
  if (d.navcancel) act(b, () => api('/api/nav/cancel', { robot: d.navcancel }), `${robotName(d.navcancel)} 이동 취소`);
  if (d.cestop) act(b, () => api('/api/estop', { robot: d.cestop }), `${robotName(d.cestop)} 정지`);
  if (d.tpstop) { teleopEnd(); api('/api/teleop', { robot: d.tpstop, linear: 0, angular: 0 }).catch(() => {}); }
  if (S) renderCommand(S);
});
// free cafe: one table -> 서빙 운영 (starts it when off and waits until the robot is idle in its pickup spot)
async function serveOne(rid, table) {
  const st = () => (S.fleet.service.robots[rid] || {});
  if (!st().running) {
    await api('/api/service', { action: 'start', robot: rid });
    const end = Date.now() + 60000;
    while (Date.now() < end && st().state !== 'idle') await new Promise((r) => setTimeout(r, 500));
  }
  if (st().state !== 'idle') throw new Error(`${robotName(rid)}: 픽업존에서 기다리는 중이 아닙니다 (${st().state || '서빙 운영 꺼짐'})`);
  return api('/api/service', { action: 'loaded', robot: rid, table });
}
// 수동 조종: repeat the command while the button is held (the server stops the robot 0.4 s after the last one)
let tpHeld = null;               // { btn, rid, timer }
function teleopSend(rid, lin, ang) {
  return api('/api/teleop', { robot: rid, linear: lin, angular: ang });
}
function teleopStart(btn) {
  teleopEnd();
  const [rid, l, a] = btn.dataset.tp.split('|');
  const [vl, va] = SPEEDS[cmdSpeed[rid] || 'slow'];
  const lin = Number(l) * vl, ang = Number(a) * va;
  btn.classList.add('held');
  const held = tpHeld = { btn, rid, timer: null };
  const tick = () => teleopSend(rid, lin, ang).catch((err) => { if (tpHeld === held) { toast(err.message, true); teleopEnd(); } });
  tick();
  held.timer = setInterval(tick, 150);
}
function teleopEnd() {
  if (!tpHeld) return;
  const { btn, rid, timer } = tpHeld;
  tpHeld = null;
  clearInterval(timer);
  btn.classList.remove('held');
  teleopSend(rid, 0, 0).catch(() => {});
}
$('cmd-robots').addEventListener('pointerdown', (e) => {
  const b = e.target.closest('button[data-tp]'); if (!b || b.disabled) return;
  e.preventDefault();
  b.setPointerCapture(e.pointerId);
  teleopStart(b);
});
['pointerup', 'pointercancel', 'lostpointercapture'].forEach((ev) => $('cmd-robots').addEventListener(ev, teleopEnd));
window.addEventListener('blur', teleopEnd);
document.addEventListener('visibilitychange', () => { if (document.hidden) teleopEnd(); });

// ------------------------------------------------------------------ 한 번에 시작 (startup)
const ST_ICON = { wait: ['대기', ''], run: ['진행 중', 'warn'], ok: ['완료', 'ok'], bad: ['실패', 'bad'] };
function renderStartup(s) {
  const st = s.fleet.startup; if (!st) return;
  $('st-steps').innerHTML = (st.steps || []).map((x, i) => {
    const [lbl, cls] = ST_ICON[x.state] || [x.state, ''];
    return `<div class="st-step ${x.state}"><b>${i + 1}. ${esc(x.name)}</b> <span class="tag ${cls}">${lbl}</span>
      <span class="muted small">${esc(x.note || '')}</span></div>`;
  }).join('') || '<span class="muted small">아직 시작 안 함</span>';
  const done = st.steps && st.steps.length && st.steps.every((x) => x.state === 'ok');
  $('st-tag').textContent = st.running ? `${st.mode === 'real' ? '실물' : '시뮬'} 시작 중` : st.error ? '실패' : done ? '준비 완료' : '';
  $('st-tag').className = 'tag ' + (st.running ? 'warn' : st.error ? 'bad' : done ? 'ok' : '');
  $('st-sim').disabled = $('st-real').disabled = !!st.running;
}
$('st-sim').addEventListener('click', (e) => act(e.target, () => api('/api/startup', { action: 'start', mode: 'sim' }), '시뮬로 한 번에 시작'));
$('st-real').addEventListener('click', (e) => act(e.target, () => api('/api/startup', { action: 'start', mode: 'real' }), '실물로 한 번에 시작'));
$('st-stop').addEventListener('click', (e) => act(e.target, () => api('/api/startup', { action: 'stop' }), '대시보드가 켠 것 모두 정지'));

// ------------------------------------------------------------------ 실행 (launch)
const lnOpts = {};               // robot -> item -> option values (kept across re-renders)
let lnSig = '', lnLog = null;    // lnLog: { robot, item, seq }
const ST_LABEL = { running: '실행 중', stopping: '정지 중…', stopped: '정지됨', done: '완료', failed: '실패', external: '밖에서 실행 중' };
function dur(sec) {
  sec = Math.floor(sec);
  const h = Math.floor(sec / 3600), m = Math.floor(sec / 60) % 60, x = sec % 60;
  return (h ? h + ':' + String(m).padStart(2, '0') : m) + ':' + String(x).padStart(2, '0');
}
function optVal(rid, item, o) {
  const v = lnOpts[rid] && lnOpts[rid][item] && lnOpts[rid][item][o.key];
  return v === undefined ? o.default : v;
}
function renderLaunch(s) {
  const sig = JSON.stringify([s.robots.map((r) => [r.id, r.alive, Object.entries(r.procs).map(([k, p]) => [k, p && p.state, p && p.pid, p && p.code])]), lnLog && [lnLog.robot, lnLog.item]]);
  const typing = document.activeElement && document.activeElement.closest && document.activeElement.closest('#ln-robots');
  if (sig !== lnSig && !typing) {
    lnSig = sig;
    $('ln-robots').innerHTML = s.robots.map((r) => {
      const cmds = r.procs._commands;
      // 자유 주행 카페 (2026-12-26): 한 대가 음료 하나씩 = 서빙 운영(음료 올림 → 그 테이블)만. 정해진 순서 '서빙 투어'는 안 보임
      const free = s.fleet && s.fleet.service && s.fleet.service.free;
      const rows = s.catalog.filter((c) => !(free && c.id === 'serve_tour')).map((c) => {
        const p = r.procs[c.id];
        const state = p ? p.state : null;
        const live = state === 'running' || state === 'stopping';
        const opts = c.options.map((o) => o.type === 'bool'
          ? `<label><input type="checkbox" data-opt="${r.id}|${c.id}|${o.key}" ${optVal(r.id, c.id, o) ? 'checked' : ''} ${live ? 'disabled' : ''}> ${esc(o.label)}</label>`
          : `<label>${esc(o.label)} <input type="text" data-opt="${r.id}|${c.id}|${o.key}" value="${esc(optVal(r.id, c.id, o))}" placeholder="${esc(o.placeholder || '')}" ${live ? 'disabled' : ''}></label>`).join('');
        const noSsh = c.id === 'bringup' && !cmds.ssh;
        const extra = c.id === 'bringup'
          ? `<div class="po">${noSsh ? 'ssh 미설정 — 로봇에서 직접:' : 'ssh ' + esc(cmds.ssh) + ' 에서:'} <code>${esc(cmds.bringup)}</code></div>` : '';
        const sel = lnLog && lnLog.robot === r.id && lnLog.item === c.id;
        return `<div class="proc ${sel ? 'sel' : ''}">
          <div class="pn">${esc(c.name)}${c.shared ? ' <span class="tag">두 로봇 공용</span>' : ''} ${state ? `<span class="st ${state}">${ST_LABEL[state] || state}${state === 'failed' || (state === 'stopped' && p.code !== null) ? ' · ' + p.code : ''}</span>` : '<span class="st">꺼짐</span>'}
            <span class="muted small" data-up="${r.id}|${c.id}"></span></div>
          <div class="pb">
            ${live ? `<button data-ln-stop="${r.id}|${c.id}">정지</button>`
                   : `<button class="primary" data-ln-start="${r.id}|${c.id}" ${noSsh || state === 'external' ? 'disabled' : ''}>${c.kind === 'task' ? '실행' : '시작'}</button>`}
            <button class="ghost" data-ln-log="${r.id}|${c.id}" ${p && p.pid ? '' : 'disabled'}>로그</button></div>
          <div class="pd">${esc(c.desc)}</div>
          ${opts ? `<div class="po">${opts}</div>` : ''}${extra}
          <div class="last" data-last="${r.id}|${c.id}"></div></div>`;
      }).join('');
      const [st, txt] = robotStatus(r);
      return `<div class="card robot-card" style="--c:${r.color}">
        <h2><span class="dot ${st}"></span>${esc(r.name)} <span class="tag">${txt}</span><span class="tag">ROS_DOMAIN_ID ${r.domain_id}</span>
          <button class="ghost tiny" data-ln-stoprobot="${r.id}">이 로봇 모두 정지</button></h2>${rows}</div>`;
    }).join('');
  }
  // fast-changing parts without rebuilding
  s.robots.forEach((r) => s.catalog.forEach((c) => {
    const p = r.procs[c.id];
    const up = document.querySelector(`[data-up="${r.id}|${c.id}"]`);
    const last = document.querySelector(`[data-last="${r.id}|${c.id}"]`);
    if (up) up.textContent = p && p.pid ? (p.state === 'running' ? '' : '실행 ') + dur(p.uptime) + ` · pid ${p.pid}` : '';
    if (last) last.textContent = p && p.last ? p.last : '';
  }));
}
$('ln-robots').addEventListener('change', (e) => {
  const k = e.target.dataset.opt; if (!k) return;
  const [rid, item, key] = k.split('|');
  ((lnOpts[rid] = lnOpts[rid] || {})[item] = lnOpts[rid][item] || {})[key] = e.target.type === 'checkbox' ? e.target.checked : e.target.value;
});
$('ln-robots').addEventListener('input', (e) => {
  const k = e.target.dataset.opt; if (!k || e.target.type === 'checkbox') return;
  const [rid, item, key] = k.split('|');
  ((lnOpts[rid] = lnOpts[rid] || {})[item] = lnOpts[rid][item] || {})[key] = e.target.value;
});
function lnStart(rid, item, btn) {
  const c = S.catalog.find((x) => x.id === item);
  const options = {};
  c.options.forEach((o) => { options[o.key] = optVal(rid, item, o); });
  return act(btn, () => api('/api/proc/start', { robot: rid, item, options }), c.shared ? `${c.name} 시작 (두 로봇 공용)` : `${robotName(rid)} ${c.name} 시작`)
    .then((r) => { if (r) openLog(rid, item); return r; });
}
$('ln-robots').addEventListener('click', (e) => {
  const b = e.target.closest('button'); if (!b) return;
  if (b.dataset.lnStart) { const [rid, item] = b.dataset.lnStart.split('|'); lnStart(rid, item, b); }
  if (b.dataset.lnStop) { const [rid, item] = b.dataset.lnStop.split('|'); act(b, () => api('/api/proc/stop', { robot: rid, item }), '정지 신호를 보냈습니다'); }
  if (b.dataset.lnLog) { const [rid, item] = b.dataset.lnLog.split('|'); openLog(rid, item); }
  if (b.dataset.lnStoprobot) act(b, () => api('/api/proc/stop_all', { robot: b.dataset.lnStoprobot }), (n) => `${robotName(b.dataset.lnStoprobot)}: ${n}개 정지`);
});
$('ln-sim-all').onclick = (e) => lnStart(S.robots[0].id, 'sim', e.target);   // one world holds every robot
$('ln-nav-all').onclick = async (e) => { for (const r of S.robots) await lnStart(r.id, 'nav2', e.target); };
$('ln-stop-all').onclick = (e) => { if (confirmInline(e.target, '한 번 더 누르면 모두 정지')) act(e.target, () => api('/api/proc/stop_all', {}), (n) => `${n}개 프로세스 정지`); };
function openLog(rid, item) {
  lnLog = { robot: rid, item, seq: 0 };
  lnSig = '';
  const c = S.catalog.find((x) => x.id === item);
  $('ln-log-title').textContent = `${robotName(rid)} · ${c ? c.name : item}`;
  $('ln-log').innerHTML = '';
  pollLog();
}
function logClass(line) {
  if (/\[대시보드\]/.test(line)) return 'd';
  if (/ERROR|FATAL|Traceback|Error:|에러|실패/.test(line)) return 'e';
  if (/WARN/.test(line)) return 'w';
  return '';
}
let logBusy = false;
async function pollLog() {
  if (!lnLog || logBusy || currentPage() !== 'launch') return;
  logBusy = true;
  try {
    const q = `/api/proc/log?robot=${encodeURIComponent(lnLog.robot)}&item=${encodeURIComponent(lnLog.item)}&after=${lnLog.seq}`;
    const d = await (await fetch(q)).json();
    const el = $('ln-log');
    if (d.reset) el.innerHTML = '';
    if (d.lines.length) {
      const frag = document.createDocumentFragment();
      d.lines.forEach((l) => { const div = document.createElement('div'); div.textContent = l; div.className = logClass(l); frag.appendChild(div); });
      el.appendChild(frag);
      while (el.childNodes.length > 3000) el.removeChild(el.firstChild);
      if ($('ln-follow').checked) el.scrollTop = el.scrollHeight;
    }
    lnLog.seq = d.seq;
    $('ln-log-cmd').textContent = d.status ? d.status.cmd + '   → ' + d.status.log_path : '—';
  } catch (e) { /* server restarting */ }
  finally { logBusy = false; }
}
setInterval(pollLog, 700);

// ------------------------------------------------------------------ odometry
let paramsShown = null;
bindSeg('od-kind', (v) => { $('od-straight-form').hidden = v !== 'straight'; $('od-rotate-form').hidden = v !== 'rotate'; });
bindSeg('od-sdir'); bindSeg('od-rdir');

$('od-apply').onclick = (e) => act(e.target, () => rapi('/api/odom/params', {
  wheel_radius: Number($('od-r').value) / 1000, wheel_separation: Number($('od-s').value) / 1000,
}), '현재 파라미터를 바꿨습니다').then(() => { paramsShown = null; });
$('od-default').onclick = (e) => act(e.target, () => rapi('/api/odom/params', {
  wheel_radius: 0.027, wheel_separation: 0.0961, source: 'pinky_params.yaml 기본값' }), '기본값').then(() => { paramsShown = null; });
$('od-read').onclick = (e) => act(e.target, () => rapi('/api/odom/read_params'), '로봇에서 읽었습니다').then(() => { paramsShown = null; });
$('od-start').onclick = (e) => {
  const kind = segValue('od-kind');
  const body = kind === 'straight'
    ? { kind, target: Number($('od-dist').value), speed: Number($('od-vel').value), direction: Number(segValue('od-sdir')) }
    : { kind, target: Number($('od-turns').value), speed: Number($('od-wel').value), direction: Number(segValue('od-rdir')) };
  act(e.target, () => rapi('/api/odom/trial', body), (id) => `시험 #${id} 시작`);
};
$('od-clear').onclick = (e) => act(e.target, () => rapi('/api/odom/clear'));
$('od-save').onclick = (e) => act(e.target, () => rapi('/api/odom/save'), (r) => `${R.name} 저장: r ${(r.wheel_radius * 1000).toFixed(3)} mm, sep ${(r.wheel_separation * 1000).toFixed(3)} mm`);
document.addEventListener('click', (e) => {
  const c = e.target.closest('[data-copy]');
  if (c) { navigator.clipboard.writeText($(c.dataset.copy).textContent).then(() => toast('복사했습니다')); }
});

function trialLabel(t) {
  const dir = t.kind === 'straight' ? (t.direction > 0 ? '앞' : '뒤') : (t.direction > 0 ? '왼' : '오');
  return t.kind === 'straight' ? `직진 ${fmt(t.target, 2)} m ${dir}` : `회전 ${fmt(deg(t.target), 0)}° ${dir}`;
}
function trialVal(t, v) { return v === null || v === undefined ? '—' : t.kind === 'straight' ? fmt(v * 1000, 1) + ' mm' : fmt(deg(v), 2) + '°'; }
function actualOf(t) {
  if (t.manual !== null && t.manual !== undefined) return [t.manual, 'manual'];
  if (t.gt !== null && t.gt !== undefined) return [t.gt, 'gt'];
  if (t.imu !== null && t.imu !== undefined) return [t.imu, 'imu'];
  return [null, null];
}
const SRC = { manual: '직접', gt: 'ground truth', imu: 'IMU' };
let trialsSig = '';
function renderOdom(s) {
  const od = s.odometry;
  const p = od.params;
  const sig = p.wheel_radius + '/' + p.wheel_separation;
  if (paramsShown !== sig && document.activeElement !== $('od-r') && document.activeElement !== $('od-s')) {
    $('od-r').value = (p.wheel_radius * 1000).toFixed(3);
    $('od-s').value = (p.wheel_separation * 1000).toFixed(3);
    paramsShown = sig;
  }
  $('od-src').textContent = od.params_source;

  // active trial
  const a = od.active;
  const running = a && (a.state === 'running' || a.state === 'settling');
  $('od-start').disabled = running || !s.odom;
  let status = s.odom ? '대기' : '/odom 없음 — 로봇 bringup 또는 시뮬을 켜세요';
  let pct = 0;
  if (a) {
    pct = Math.max(0, Math.min(1, a.progress / a.target)) * 100;
    status = { running: '주행 중…', settling: '정지 후 안정화…', measure: '실측값을 표에 입력하세요', done: '완료', aborted: '중단: ' + a.message }[a.state]
      + ` · #${a.id} ${trialLabel(a)} · ${trialVal(a, Math.abs(a.progress))}`;
  }
  $('od-bar').style.width = pct + '%';
  $('od-status').textContent = status;
  const o = s.odom;
  $('od-live').innerHTML = o ? `<span>odom <b>${fmt(o[0], 3)}, ${fmt(o[1], 3)} m · ${fmt(deg(o[2]), 1)}°</b></span>
    <span>v <b>${fmt(s.odom_twist[0], 3)}</b> m/s</span><span>ω <b>${fmt(s.odom_twist[1], 2)}</b> rad/s</span>` : '';
  const shown = a || od.trials[od.trials.length - 1];
  drawTrajectory(shown);

  // trials table (rebuild only when something changed and nobody is typing in it)
  const tsig = JSON.stringify(od.trials.map((t) => [t.id, t.state, t.odom, t.gt, t.imu, t.manual, t.estimate]));
  const typing = document.activeElement && document.activeElement.closest && document.activeElement.closest('#od-trials');
  if (tsig !== trialsSig && !typing) {
    trialsSig = tsig;
    $('od-empty').hidden = od.trials.length > 0;
    $('od-trials').querySelector('tbody').innerHTML = od.trials.slice().reverse().map((t) => {
      const [act, src] = actualOf(t);
      let err = '—', cls = '';
      if (act !== null && t.odom) {
        const e = (t.odom / act - 1) * 100;
        err = (e > 0 ? '+' : '') + fmt(e, 2) + '%';
        cls = Math.abs(e) < 1 ? 'err-ok' : Math.abs(e) < 3 ? 'err-mid' : 'err-bad';
      }
      const est = t.estimate ? fmt(t.estimate * 1000, 3) + (t.kind === 'straight' ? ' r' : ' sep') : '—';
      const unit = t.kind === 'straight' ? 'mm' : '° 오차';
      const ph = t.kind === 'straight' ? '실제 mm' : '+더/-덜';
      const inp = t.odom !== null
        ? `<input data-manual="${t.id}" type="number" step="${t.kind === 'straight' ? 1 : 0.5}" placeholder="${ph}" value="${t.manual_input ?? ''}" title="${unit}">`
        : '';
      const state = { running: '주행', settling: '안정화', aborted: '중단', measure: '입력 대기', done: '' }[t.state];
      return `<tr class="${t === a && running ? 'active' : ''}">
        <td>${t.id}</td><td>${trialLabel(t)}${state ? ` <span class="tag ${t.state === 'aborted' ? 'bad' : 'warn'}">${state}</span>` : ''}</td>
        <td>${trialVal(t, t.odom)}</td><td>${trialVal(t, act)}</td>
        <td>${src ? `<span class="src ${src}">${SRC[src]}</span>` : '—'}</td>
        <td class="${cls}">${err}</td><td>${est}</td><td>${inp}</td>
        <td><button class="x" data-del="${t.id}" title="삭제">✕</button></td></tr>`;
    }).join('');
  }

  // result
  const sm = od.summary;
  const showRes = (key, big, delta, cur) => {
    const st = sm[key];
    const val = sm.proposed[key];
    $(big).innerHTML = `${fmt(val * 1000, 3)}<small> mm</small>`;
    if (st) {
      const ch = (val / cur - 1) * 100;
      $(delta).textContent = `${ch >= 0 ? '+' : ''}${fmt(ch, 2)}% · ±${fmt(st.std * 1000, 3)} mm · ${st.n}회`;
    } else {
      $(delta).textContent = '시험 없음 — 현재 값 유지';
    }
  };
  showRes('wheel_radius', 'res-r', 'res-r-d', p.wheel_radius);
  showRes('wheel_separation', 'res-s', 'res-s-d', p.wheel_separation);
  $('od-save').disabled = !sm.wheel_radius && !sm.wheel_separation;
  $('od-cmd').textContent = od.command;
  const sv = od.saved;
  $('od-saved').textContent = sv ? `저장됨 ${sv.updated}: r ${fmt(sv.wheel_radius * 1000, 3)} mm, sep ${fmt(sv.wheel_separation * 1000, 3)} mm` : '아직 저장한 결과가 없습니다.';
}
$('od-trials').addEventListener('change', (e) => {
  const id = e.target.dataset.manual; if (!id) return;
  const v = e.target.value === '' ? null : Number(e.target.value);
  act(null, () => rapi('/api/odom/manual', { id: Number(id), value: v }));
  trialsSig = '';
});
$('od-trials').addEventListener('click', (e) => {
  const b = e.target.closest('[data-del]'); if (!b) return;
  act(b, () => rapi('/api/odom/delete', { id: Number(b.dataset.del) }));
});

// trajectory: both paths moved to their own start pose (start at origin, facing +x)
function local(path) {
  if (!path || !path.length) return [];
  const [x0, y0, t0] = path[0];
  const c = Math.cos(-t0), s = Math.sin(-t0);
  return path.map(([x, y]) => [(x - x0) * c - (y - y0) * s, (x - x0) * s + (y - y0) * c]);
}
function drawTrajectory(t) {
  const cv = $('od-canvas');
  const dpr = window.devicePixelRatio || 1;
  const W = cv.clientWidth, H = W * 300 / 420;
  if (cv.width !== Math.round(W * dpr)) { cv.width = Math.round(W * dpr); cv.height = Math.round(H * dpr); }
  const ctx = cv.getContext('2d');
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.clearRect(0, 0, W, H);
  const od = t ? local(t.path) : [], gt = t ? local(t.gt_path) : [];
  const pts = od.concat(gt, [[0, 0]]);
  let minX = Math.min(...pts.map((p) => p[0])), maxX = Math.max(...pts.map((p) => p[0]));
  let minY = Math.min(...pts.map((p) => p[1])), maxY = Math.max(...pts.map((p) => p[1]));
  const span = Math.max(maxX - minX, maxY - minY, 0.3) * 1.25;
  const cx = (minX + maxX) / 2, cy = (minY + maxY) / 2;
  const k = Math.min(W, H) / span;
  const X = (x) => W / 2 + (x - cx) * k, Y = (y) => H / 2 - (y - cy) * k;
  // grid 10 cm
  ctx.strokeStyle = '#1b2433'; ctx.lineWidth = 1;
  const step = span > 3 ? 0.5 : 0.1;
  for (let gx = Math.floor((cx - span) / step) * step; gx < cx + span; gx += step) { ctx.beginPath(); ctx.moveTo(X(gx), 0); ctx.lineTo(X(gx), H); ctx.stroke(); }
  for (let gy = Math.floor((cy - span) / step) * step; gy < cy + span; gy += step) { ctx.beginPath(); ctx.moveTo(0, Y(gy)); ctx.lineTo(W, Y(gy)); ctx.stroke(); }
  ctx.fillStyle = '#5c6a80'; ctx.font = '11px system-ui';
  ctx.fillText(`격자 ${step * 100} cm · 시작점 기준`, 8, H - 8);
  const line = (p, color, w) => {
    if (p.length < 2) return;
    ctx.strokeStyle = color; ctx.lineWidth = w; ctx.beginPath();
    p.forEach(([x, y], i) => (i ? ctx.lineTo(X(x), Y(y)) : ctx.moveTo(X(x), Y(y)))); ctx.stroke();
  };
  line(gt, '#4fb3ff', 3); line(od, '#ff5fa2', 1.8);
  // robot at start
  ctx.fillStyle = '#e6ebf2'; ctx.beginPath(); ctx.arc(X(0), Y(0), 4, 0, 7); ctx.fill();
  ctx.strokeStyle = '#e6ebf2'; ctx.lineWidth = 1.5; ctx.beginPath(); ctx.moveTo(X(0), Y(0)); ctx.lineTo(X(0) + 16, Y(0)); ctx.stroke();
  if (!t) { ctx.fillStyle = '#8592a6'; ctx.fillText('시험을 시작하면 궤적이 그려집니다', 12, 20); }
  else { ctx.fillStyle = '#8592a6'; ctx.fillText(`#${t.id} ${trialLabel(t)}`, 12, 20); }
}

// ------------------------------------------------------------------ camera
let streamOn = false;
function updateStream() {
  const want = currentPage() === 'calib' && currentTab() === 'camera' && !!SEL;
  const src = want ? `/api/camera/stream?robot=${encodeURIComponent(SEL)}&w=960` : '';
  if (want === streamOn && $('cam-img').dataset.src === src) return;
  streamOn = want;
  $('cam-img').dataset.src = src;
  $('cam-img').src = want ? src + '&t=' + Date.now() : '';
}
let boardShown = false, thumbsSig = '';
function renderCamera(s) {
  const c = s.camera;
  const hasFrame = !!c.frame_size;
  $('cam-none').hidden = hasFrame;
  if (hasFrame && !$('cam-img').src.includes('stream')) { streamOn = false; updateStream(); }
  const f = $('cam-found');
  f.textContent = !hasFrame ? '영상 없음' : c.live_found ? '보드 찾음' : '보드 없음';
  f.className = 'tag ' + (!hasFrame ? 'bad' : c.live_found ? 'ok' : '');
  if (!boardShown) {
    $('cb-cols').value = c.board.cols; $('cb-rows').value = c.board.rows; $('cb-sq').value = c.board.square_mm;
    $('cam-topic').value = s.topics.camera.name;
    boardShown = true;
  }
  $('cam-undist').checked = c.undistort;
  $('cam-count').textContent = `${c.samples.length}장` + (c.samples.length < 10 ? ' / 권장 10+' : '');
  $('cam-count').className = 'tag ' + (c.samples.length >= 10 ? 'ok' : 'warn');
  const names = { x: '좌우', y: '상하', size: '거리', skew: '기울기' };
  $('cov').innerHTML = Object.entries(c.coverage).map(([k, v]) =>
    `<div class="cov-row"><span>${names[k]}</span><div class="cov-bar"><div class="${v >= 1 ? 'full' : ''}" style="width:${v * 100}%"></div></div><span>${fmt(v * 100, 0)}%</span></div>`).join('')
    + (c.live_view ? `<div class="muted small">지금 보드: 좌우 ${fmt(c.live_view.x * 100, 0)}% · 상하 ${fmt(c.live_view.y * 100, 0)}% · 크기 ${fmt(c.live_view.size * 100, 0)}% · 기울기 ${fmt(c.live_view.skew * 100, 0)}%</div>` : '');
  $('cam-calib').disabled = c.samples.length < 4 || !!c.busy;
  $('cam-calib').textContent = c.busy ? '계산 중…' : '계산';

  const sig = JSON.stringify(c.samples.map((x) => [x.file, x.error]));
  if (sig !== thumbsSig) {
    thumbsSig = sig;
    const errs = c.samples.map((x) => x.error).filter((x) => x !== null);
    const mean = errs.length ? errs.reduce((a, b) => a + b, 0) / errs.length : null;
    $('thumbs').innerHTML = c.samples.length ? c.samples.map((x, i) => {
      const bad = mean !== null && x.error > 2 * mean && x.error > 0.5;
      return `<div class="thumb ${bad ? 'bad' : ''}"><img loading="lazy" src="/api/camera/thumb?robot=${encodeURIComponent(SEL)}&i=${i}&f=${encodeURIComponent(x.file)}">
        <button class="x" data-cdel="${i}" title="삭제">✕</button>
        <div class="meta"><span>${i + 1}. ${x.source === 'folder' ? '폴더' : '캡처'}</span><span>${x.error !== null ? fmt(x.error, 3) + ' px' : ''}</span></div></div>`;
    }).join('') : '<p class="muted small">아직 없습니다. 보드가 초록으로 잡히면 캡처하세요.</p>';
  }
  const r = c.result;
  if (r) {
    const K = r.K;
    const q = r.rms < 0.5 ? 'ok' : r.rms < 1 ? 'warn' : 'bad';
    $('cam-result').innerHTML = `
      <div class="big-pair"><div><div class="lbl">RMS 재투영 오차</div><div class="big">${fmt(r.rms, 3)}<small> px</small></div>
      <span class="tag ${q}">${q === 'ok' ? '좋음' : q === 'warn' ? '보통' : '다시 찍기'}</span></div>
      <div><div class="lbl">해상도 · 화각</div><div class="big" style="font-size:18px">${r.width}×${r.height}</div><div class="delta">${fmt(r.fov_deg[0], 1)}° × ${fmt(r.fov_deg[1], 1)}°</div></div></div>
      <dl class="kv"><dt>fx, fy</dt><dd>${fmt(K[0][0], 2)}, ${fmt(K[1][1], 2)}</dd><dt>cx, cy</dt><dd>${fmt(K[0][2], 2)}, ${fmt(K[1][2], 2)}</dd>
      <dt>왜곡 k1 k2 p1 p2 k3</dt><dd>${r.D.map((v) => fmt(v, 4)).join('  ')}</dd>
      <dt>사진 · 보드</dt><dd>${r.views}장 · ${r.board.cols}×${r.board.rows}, ${r.board.square_mm} mm · ${r.time}</dd></dl>`;
  }
  $('cam-save').disabled = !r;
  const saved = S && S.calib_file;
  $('cam-saved').textContent = r ? `저장 위치: ${c.dir}/front_camera.yaml (+ camera_matrix.npy, dist_coeffs.npy)` : '';
}
$('cam-capture').onclick = (e) => act(e.target, () => rapi('/api/camera/capture'), (n) => `캡처 ${n}장째`);
$('cam-topic-set').onclick = (e) => act(e.target, () => rapi('/api/camera/topic', { topic: $('cam-topic').value.trim() }), '카메라 토픽 변경').then(() => { streamOn = false; updateStream(); });
$('cb-apply').onclick = (e) => act(e.target, () => rapi('/api/camera/board', { cols: Number($('cb-cols').value), rows: Number($('cb-rows').value), square_mm: Number($('cb-sq').value) }), '보드 설정 적용');
$('cam-load').onclick = (e) => act(e.target, () => rapi('/api/camera/load_dir', { path: $('cam-dir').value.trim() }), (r) => `${r.added}장 추가, ${r.missed}장 실패`);
$('cam-calib').onclick = (e) => act(e.target, () => rapi('/api/camera/calibrate'), (r) => `RMS ${r.rms.toFixed(3)} px`);
$('cam-clear').onclick = (e) => { if (confirmInline(e.target)) act(e.target, () => rapi('/api/camera/clear'), '모두 지웠습니다'); };
$('cam-save').onclick = (e) => act(e.target, () => rapi('/api/camera/save'), (p) => '저장: ' + p);
$('cam-undist').onchange = (e) => act(null, () => rapi('/api/camera/undistort', { on: e.target.checked }));
$('thumbs').addEventListener('click', (e) => {
  const b = e.target.closest('[data-cdel]'); if (!b) return;
  act(b, () => rapi('/api/camera/delete', { index: Number(b.dataset.cdel) }));
});
// two-click confirm without a modal dialog
function confirmInline(btn, text = '한 번 더 누르면 삭제') {
  if (btn.dataset.armed) { delete btn.dataset.armed; btn.textContent = btn.dataset.label; return true; }
  btn.dataset.label = btn.textContent; btn.dataset.armed = '1'; btn.textContent = text;
  setTimeout(() => { if (btn.dataset.armed) { delete btn.dataset.armed; btn.textContent = btn.dataset.label; } }, 3000);
  return false;
}

// ------------------------------------------------------------------ imu
const gyroHist = [];
function imuHistory(s) {
  if (s.imu) { gyroHist.push(s.imu.gyro[2]); if (gyroHist.length > 150) gyroHist.shift(); }
}
let imuTopicShown = false;
function renderImu(s) {
  const t = s.topics.imu;
  if (!imuTopicShown) { $('imu-topic').value = t.name; imuTopicShown = true; }
  $('imu-hz').textContent = t.age !== null && t.age < 1.5 ? fmt(t.hz, 0) + ' Hz' : '데이터 없음';
  $('imu-hz').className = 'tag ' + (t.age !== null && t.age < 1.5 ? 'ok' : 'bad');
  const m = s.imu;
  $('imu-live').innerHTML = m ? `
    <dt>gyro</dt><dd>${m.gyro.map((v) => fmt(v, 3)).join(', ')}</dd>
    <dt>accel</dt><dd>${m.accel.map((v) => fmt(v, 2)).join(', ')} · |a| ${fmt(Math.hypot(...m.accel), 3)}</dd>
    <dt>yaw</dt><dd>${fmt(deg(m.yaw), 1)}°</dd>` : `<dt>상태</dt><dd>${esc(t.name)} 를 받지 못함 (실물 로봇에서 pinky_imu_bno055 실행 필요)</dd>`;
  drawSpark();
  const ic = s.imu_calib;
  $('imu-sample').disabled = ic.sampling || !m;
  const r = ic.result;
  if (r) {
    const gq = Math.abs(r.accel_norm_error_pct) < 2 ? 'ok' : Math.abs(r.accel_norm_error_pct) < 5 ? 'warn' : 'bad';
    $('imu-result').innerHTML = `<dl class="kv">
      <dt>|a| (9.807)</dt><dd><span class="tag ${gq}">${fmt(r.accel_norm, 3)} m/s² (${r.accel_norm_error_pct >= 0 ? '+' : ''}${fmt(r.accel_norm_error_pct, 2)}%)</span></dd>
      <dt>기울기</dt><dd>${fmt(r.tilt_deg, 2)}°</dd>
      <dt>gyro bias</dt><dd>${r.gyro_bias.map((v) => fmt(v, 4)).join(', ')}</dd>
      <dt>gyro 노이즈 σ</dt><dd>${r.gyro_std.map((v) => fmt(v, 4)).join(', ')}</dd>
      <dt>accel 노이즈 σ</dt><dd>${r.accel_std.map((v) => fmt(v, 3)).join(', ')}</dd>
      <dt>표본</dt><dd>${r.n}개 / ${fmt(r.seconds, 0)} s · ${r.time}</dd></dl>`;
  }
  $('imu-save').disabled = !r;
  const rot = s.odometry.trials.filter((x) => x.kind === 'rotate' && x.gyro_unit);
  if (rot.length) {
    const u = rot[rot.length - 1];
    const g = u.gyro_unit;
    $('imu-unit').innerHTML = `<dl class="kv"><dt>시험</dt><dd>#${u.id} ${trialLabel(u)}</dd>
      <dt>gyro z / odom ω</dt><dd>${fmt(g.ratio, 2)} (${g.n} 표본)</dd>
      <dt>판정</dt><dd><span class="tag ${g.unit === 'rad/s' ? 'ok' : 'warn'}">${g.unit}</span> ${g.unit === 'deg/s' ? '— rad/s로 바꿔야 sensor_msgs/Imu 규약에 맞음' : ''}</dd>
      <dt>방향</dt><dd>${g.sign_ok ? '같음 (반시계 +)' : '<span class="tag bad">반대</span> IMU 장착 방향 확인'}</dd>
      <dt>IMU 회전각</dt><dd>${trialVal(u, u.imu)} (odom ${trialVal(u, u.odom)})</dd></dl>`;
  }
}
function drawSpark() {
  const cv = $('imu-spark'); const dpr = window.devicePixelRatio || 1;
  const W = cv.clientWidth, H = 90;
  if (cv.width !== Math.round(W * dpr)) { cv.width = Math.round(W * dpr); cv.height = Math.round(H * dpr); }
  const ctx = cv.getContext('2d'); ctx.setTransform(dpr, 0, 0, dpr, 0, 0); ctx.clearRect(0, 0, W, H);
  ctx.fillStyle = '#5c6a80'; ctx.font = '11px system-ui'; ctx.fillText('gyro z (최근 30 s)', 8, 14);
  if (gyroHist.length < 2) return;
  const m = Math.max(0.05, ...gyroHist.map(Math.abs));
  ctx.strokeStyle = '#243044'; ctx.beginPath(); ctx.moveTo(0, H / 2); ctx.lineTo(W, H / 2); ctx.stroke();
  ctx.strokeStyle = '#f5b942'; ctx.lineWidth = 1.5; ctx.beginPath();
  gyroHist.forEach((v, i) => { const x = i / 149 * W, y = H / 2 - v / m * (H / 2 - 8); i ? ctx.lineTo(x, y) : ctx.moveTo(x, y); });
  ctx.stroke();
}
$('imu-topic-set').onclick = (e) => act(e.target, () => rapi('/api/imu/topic', { topic: $('imu-topic').value.trim() }), 'IMU 토픽 변경');
$('imu-sample').onclick = (e) => {
  const sec = Number($('imu-sec').value);
  const t0 = Date.now();
  const timer = setInterval(() => { $('imu-bar').style.width = Math.min(100, (Date.now() - t0) / (sec * 10)) + '%'; }, 100);
  act(e.target, () => rapi('/api/imu/sample', { seconds: sec }), '정지 측정 완료').finally(() => { clearInterval(timer); $('imu-bar').style.width = '0'; });
};
$('imu-save').onclick = (e) => act(e.target, () => rapi('/api/imu/save'), (p) => '저장: ' + p);

// ------------------------------------------------------------------ global keys
$('estop').onclick = () => act(null, () => api('/api/estop', {}), '전체 비상 정지 (서빙 1 · 서빙 2)');
document.addEventListener('keydown', (e) => {
  if (e.target.tagName === 'INPUT') return;
  if (e.code === 'Space') { e.preventDefault(); $('estop').click(); }
  if (e.key === 'c' && currentPage() === 'calib' && currentTab() === 'camera') $('cam-capture').click();
});

// ------------------------------------------------------------------ start
loadMap();
const [p0, t0, r0] = (location.hash.slice(1) || 'calib/odom').split('/');
SEL = r0 || null;
show(TITLES[p0] ? p0 : 'calib', t0 && t0 !== '-' ? t0 : undefined);
connect();
window.addEventListener('resize', () => { if (S && currentPage() === 'monitor') drawMap(S); });

$('mon-strip').addEventListener('change', (e) => {
  if (e.target.id !== 'traffic-on') return;
  act(e.target, () => api('/api/traffic', { enabled: e.target.checked }), (on) => (on ? '교통 정리 켬' : '교통 정리 끔'));
});
