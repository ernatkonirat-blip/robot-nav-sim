/* Робот навигациясы симуляторы: сайт бөлігі.
   Барлық есептеу Python серверінде (/api/run, /api/batch), бұл файл тек нәтижені көрсетеді. */
{
const $ = id => document.getElementById(id);
const D2R = Math.PI / 180;
const METHODS = [
  { k: 'odo', n: 'Одометрия', c: '--odo' },
  { k: 'ins', n: 'INS (IMU)', c: '--ins' },
  { k: 'hyb', n: 'Біріктірілген', c: '--hyb' }];
const MODE_INFO = {
  path: { t: '1. Берілген жолмен жүру', note: 'Робот берілген немесе өзің сызған траекториямен жүреді (pure pursuit). Ол өз орнын біріктірілген әдіспен біледі, ал үш локализация әдісі нақты траекториямен салыстырылады: бұл 1-нұсқаның негізгі тәжірибесі.' },
  static: { t: '2. Статикалық кедергілерді айналып өту', note: 'Робот картаны білмейді. Алдыңғы VL53L0X арқылы орнында 360° айналып сканерлейді, өлшеулерді жадындағы торлы картаға жинайды да, A* әдісімен жол тауып, оның белгілі бөлігімен жүреді. Сосын қайтадан сканерлейді.' },
  dynamic: { t: '3. Қозғалатын кедергілерден қашу', note: 'Адамдар мен арбалар роботты байқамай өз жолымен жүреді. Робот оларды VL53L0X арқылы танып, жылдамдығын бағалайды да, TTC мен CPA есептейді: қауіп жоғары болса тоқтап күтеді, орташа болса баяулайды. Бір сенсор бүйірді көрмейтінін ескеріңіз.' },
  mapping: { t: '4. Карта құру (Occupancy Grid)', note: 'Робот 11 нүктені аралап, әр нүктеде 360° айналып VL53L0X арқылы торлы карта салады. Төрт карта қатар құрылады: нақты орын, одометрия, INS және біріктірілген әдіс бойынша. Айырмашылық локализация қатесінің картаға әсерін көрсетеді.' } };
const STATE_KK = { scan: '360° сканерлеу', plan: 'жол жоспарлау (A*)', move: 'жолмен жүру', wait: 'тоқтап күту (қауіп жоғары)', bump: 'тірелді: кері шегіну', stop: 'тоқтау (ZUPT)', turn: 'орнында бұрылу', go: 'жолмен жүру' };
const RISK_KK = ['төмен', 'орташа', 'жоғары'];

let R = null, fi = 0, playing = false, speed = 4, mode = 'path', scen = 'S1', mapSrc = 'tru';
let drawing = false, customPts = [], drawView = [-0.6, 2.6, -1.2, 2.2], dragging = false;
const layers = { cone: true, mem: true, traj: true, trk: true, ghost: true };
const show = { tru: true, odo: true, ins: true, hyb: true };
let series = null, view = null, prevEnc = [0, 0], flash = [0, 0];
const mapCache = new Map();

/* ---------- көмекші ---------- */
const probe = document.createElement('i'); probe.style.display = 'none'; document.body.appendChild(probe);
function col(v) { probe.style.color = `var(${v})`; return getComputedStyle(probe).color; }
function fit(cv) {
  const W = cv.clientWidth, H = cv.clientHeight, d = devicePixelRatio || 1;
  if (cv.width !== Math.round(W * d) || cv.height !== Math.round(H * d)) { cv.width = Math.round(W * d); cv.height = Math.round(H * d); }
  const c = cv.getContext('2d'); c.setTransform(d, 0, 0, d, 0, 0); return [c, W, H];
}
const esc = s => String(s).replace(/[&<>"']/g, ch => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' }[ch]));
const fmt = (v, d = 3) => (v === null || v === undefined || !isFinite(v)) ? '—' : (+v).toFixed(d);
const get = (o, p) => p.split('.').reduce((a, k) => (a == null ? a : a[k]), o);

/* ---------- робот сызбасы (дене координаталары, м) ---------- */
const PARTS = [   // 4WD робот, үстінен (x — алға, y — солға), м. Бастау нүктесі — бұрылу центрі (симуляциядағы осьтің орны), шасси 5 см алда
  [-0.062, -0.046, 0.218, 0.092, '#2b2f36'],                                         // шасси
  [-0.062, -0.052, 0.034, 0.104, '#121418'], [-0.058, -0.04, 0.026, 0.08, '#24272d'], // батарея 2×18650 (артта)
  [0.072, 0.02, 0.05, 0.026, '#f2c218'], [0.072, -0.046, 0.05, 0.026, '#f2c218'],    // алдыңғы моторлар
  [-0.022, 0.02, 0.05, 0.026, '#f2c218'], [-0.022, -0.046, 0.05, 0.026, '#f2c218'],  // артқы моторлар
  [0.077, 0.048, 0.066, 0.026, '#151515'], [0.077, -0.074, 0.066, 0.026, '#151515'], // алдыңғы дөңгелектер
  [-0.043, 0.048, 0.066, 0.026, '#151515'], [-0.043, -0.074, 0.066, 0.026, '#151515'], // артқы дөңгелектер
  [-0.024, -0.022, 0.043, 0.043, '#d7263d'], [-0.014, -0.008, 0.012, 0.016, '#111'],   // L298N
  [0.024, -0.032, 0.058, 0.064, '#1b1d22'], [0.038, -0.013, 0.03, 0.026, '#3a3e46'], // ESP32 + шилд
  [0.086, -0.03, 0.02, 0.06, '#e6e6e6'],                                             // макет тақта
  [0.094, -0.044, 0.024, 0.018, '#2a5db0'],                                          // MPU-9250
  [0.116, -0.012, 0.024, 0.024, '#2b6cd6'],                                          // SG90 серво
  [0.146, -0.04, 0.012, 0.08, '#9bd02f']];                                           // алдыңғы бампер
const WHEELS = [[0.077, 0.048, 'l'], [0.077, -0.074, 'r'], [-0.043, 0.048, 'l'], [-0.043, -0.074, 'r']];
function drawRobot(c, s, al, ar, lidar) {
  for (const [x, y, l, w, f] of PARTS) { c.fillStyle = f; c.fillRect(x * s, y * s, l * s, w * s); c.strokeStyle = 'rgba(0,0,0,.5)'; c.lineWidth = 0.6; c.strokeRect(x * s, y * s, l * s, w * s); }
  c.strokeStyle = '#666'; c.lineWidth = 1;
  for (const [x0, y0, side] of WHEELS) {                 // протектор айналымды көрсетеді
    const ang = side === 'l' ? al : ar, sp = 0.012, off = ((ang * 0.033) % sp + sp) % sp;
    for (let x = x0 + off; x < x0 + 0.066; x += sp) { c.beginPath(); c.moveTo(x * s, y0 * s); c.lineTo(x * s, (y0 + 0.026) * s); c.stroke(); }
  }
  if (lidar) for (const [sx, sy, sa] of lidar) {          // VL53L0X (серво үстінде)
    c.save(); c.translate(sx * s, sy * s); c.rotate(sa);
    c.fillStyle = '#6b2fa3'; c.fillRect(-0.008 * s, -0.009 * s, 0.013 * s, 0.018 * s);
    c.fillStyle = '#111'; c.fillRect(0.002 * s, -0.004 * s, 0.004 * s, 0.008 * s); c.restore();
  }
  c.fillStyle = '#fff'; c.beginPath(); c.moveTo(0.175 * s, 0); c.lineTo(0.158 * s, 0.01 * s); c.lineTo(0.158 * s, -0.01 * s); c.fill();
}

/* ---------- браузердегі Python (worker.js, Pyodide) ---------- */
const WORKER_URL = new URLSearchParams(location.search).get('worker') || 'worker.js?v=20261208b';
const worker = new Worker(WORKER_URL);
let pyReady = false, reqId = 0;
const pending = new Map();
worker.onmessage = e => {
  let d = e.data;
  if (typeof d === 'string') d = JSON.parse(d);               // Python ішінен келген прогресс хабары
  if (d.type === 'status') { $('busyText').textContent = d.text; return; }
  if (d.type === 'ready') { pyReady = true; $('busyText').textContent = 'Python есептеп жатыр...'; return; }
  if (d.type === 'fatal') { $('err').textContent = 'Python жүктелмеді: ' + d.error + '. Интернетке қосылуды тексеріңіз.'; $('busy').classList.remove('on'); return; }
  if (d.type === 'progress') { const p = pending.get(d.job); if (p && p.onProgress) p.onProgress(d); return; }
  const p = pending.get(d.id); if (!p) return;
  pending.delete(d.id);
  d.ok ? p.resolve(JSON.parse(d.json)) : p.reject(new Error(d.error));
};
function callPy(type, args, onProgress) {
  return new Promise((resolve, reject) => { const id = ++reqId; pending.set(id, { resolve, reject, onProgress }); worker.postMessage({ id, type, args }); });
}
window.NAV = { callPy, drawRobot, col, fit, isReady: () => pyReady };
const clampPts = P => P.slice(0, 400).map(p => [Math.max(-4, Math.min(4, +p[0])), Math.max(-4, Math.min(4, +p[1]))]);

/* ---------- Python-ға сұрау ---------- */
async function runSim() {
  $('busy').classList.add('on'); $('bRun').disabled = true; $('err').textContent = '';
  playing = false; updPlay();
  try {
    const path = $('path').value;
    if (mode === 'path' && path === 'custom' && customPts.length < 1) { setDrawing(true); throw new Error('Алдымен алаңға траекторияны сызыңыз'); }
    const args = { mode, scen, seed: Math.max(1, Math.round(+$('seed').value || 1)), path,
      side: Math.min(3, Math.max(0.3, +$('side').value || 1)), custom: path === 'custom' ? clampPts(customPts) : null,
      n_sensors: +$('sensors').value === 3 ? 3 : 1, frames: true };
    R = await callPy('run', args);
    prepare();
    fi = 0; playing = true; updPlay();
    setDrawing(false);
  } catch (e) { $('err').textContent = 'Қате: ' + e.message + ''; }
  $('busy').classList.remove('on'); $('bRun').disabled = false;
}

function prepare() {
  const F = R.frames;
  series = { t: F.map(f => f.t) };
  for (const m of METHODS) series[m.k] = F.map(f => Math.hypot(f[m.k][0] - f.tr[0], f[m.k][1] - f.tr[1]));
  series.tho = F.map(f => Math.abs(Math.atan2(Math.sin(f.odo[2] - f.tr[2]), Math.cos(f.odo[2] - f.tr[2]))) / D2R);
  series.thg = F.map(f => Math.abs(Math.atan2(Math.sin(f.hyb[2] - f.tr[2]), Math.cos(f.hyb[2] - f.tr[2]))) / D2R);
  series.cl = F.map(f => f.cl ?? null);
  series.front = F.map(f => f.tof ? (f.tof[(f.tof.length - 1) >> 1][1] ? f.tof[(f.tof.length - 1) >> 1][0] : null) : null);
  series.ttc = F.map(f => f.ttc == null ? null : Math.min(6, f.ttc));
  series.cpa = F.map(f => f.cpa == null ? null : Math.min(3, f.cpa));
  series.risk = F.map(f => f.risk ?? 0);
  series.v = F.map(f => f.cmd[0]); series.w = F.map(f => f.cmd[1]);
  // көрініс шекарасы
  if (R.world) { const [W, H] = R.world.size; view = [-0.25, W + 0.25, -0.25, H + 0.25]; }
  else {
    let x0 = Infinity, x1 = -Infinity, y0 = Infinity, y1 = -Infinity;
    const add = (x, y) => { x0 = Math.min(x0, x); x1 = Math.max(x1, x); y0 = Math.min(y0, y); y1 = Math.max(y1, y); };
    for (const f of F) { add(f.tr[0], f.tr[1]); add(f.odo[0], f.odo[1]); add(f.hyb[0], f.hyb[1]); }
    for (const p of R.planned || []) add(p[0], p[1]);
    const tx0 = x0, tx1 = x1, ty0 = y0, ty1 = y1;
    for (const f of F) { add(Math.max(tx0 - 1, Math.min(tx1 + 1, f.ins[0])), Math.max(ty0 - 1, Math.min(ty1 + 1, f.ins[1]))); }
    view = [x0 - 0.35, x1 + 0.35, y0 - 0.35, y1 + 0.35];
  }
  mapCache.clear(); memImg = null;
  $('scrub').max = F.length - 1; prevEnc = [0, 0];
  $('mapwrap').classList.toggle('on', !!R.map);
  renderStatic();
}

/* ---------- қорытынды көрсеткіштер ---------- */
function renderStatic() {
  const m = R.metrics, kv = [];
  const box = (label, val, cls = '') => kv.push(`<div>${label}<b class="${cls}">${val}</b></div>`);
  if (R.mode === 'path') {
    box('Нақты жол L', fmt(m.L_true, 2) + ' м'); box('Соңғы нүкте қатесі', fmt(m.e_end, 3) + ' м', m.e_end < 0.1 ? 'ok' : 'bad');
    box('Дрейф (біріктірілген)', fmt(m.hyb.drift, 2) + ' %'); box('Дрейф (одометрия)', fmt(m.odo.drift, 2) + ' %');
  } else if (R.mode === 'mapping') {
    box('IoU: біріктірілген', fmt(m.iou.hyb, 1) + ' %'); box('IoU: одометрия', fmt(m.iou.odo, 1) + ' %');
    box('IoU: нақты орын', fmt(m.iou.tru, 1) + ' %'); box('Зерттелген аумақ', fmt(m.explored, 1) + ' %');
    box('Өтілген нүктелер', `${m.wp_done} / ${m.wp_total}`); box('Соқтығысу N<sub>c</sub>', m.Nc, m.Nc ? 'bad' : 'ok');
    box('IoU ±1 ұяшық (біріктірілген)', fmt(m.iou_tol.hyb, 1) + ' %'); box('Уақыт', fmt(m.T, 0) + ' с');
  } else {
    box('Нәтиже', m.success ? 'Сәтті' : (m.reached ? 'Жетті, бірақ дәл емес' : 'Жетпеді'), m.success ? 'ok' : 'bad');
    box('Мақсатқа қате e<sub>g</sub>', fmt(m.e_goal, 3) + ' м', m.e_goal < 0.3 ? 'ok' : 'bad');
    box('Қозғалыс уақыты T<sub>m</sub>', m.T_m ? fmt(m.T_m, 1) + ' с' : '—'); box('Жол L / η<sub>L</sub>', `${fmt(m.L_true, 2)} м / ${fmt(m.eta, 0)} %`);
    box('Мин. қашықтық d<sub>min</sub>', fmt(m.dmin, 3) + ' м', m.dmin > 0 ? 'ok' : 'bad'); box('Соқтығысу N<sub>c</sub>', m.Nc, m.Nc ? 'bad' : 'ok');
    box('A* жоспарлау t<sub>p</sub>', `${fmt(m.plan_ms, 1)} мс × ${m.n_plans}`);
    if (R.mode === 'dynamic') box('Жоғары қауіп уақыты', fmt(m.risk_hi, 1) + ' %'); else box('Тірелу саны', m.bumps, m.bumps ? 'bad' : 'ok');
  }
  $('kv').innerHTML = kv.join('');
  $('loc').tBodies[0].innerHTML = METHODS.map(x => { const q = m[x.k]; return `<tr><td style="white-space:nowrap"><span class="dot" style="background:var(${x.c})"></span>${x.n}</td><td>${fmt(q.RMSE)}</td><td>${fmt(q.eg)}</td><td>${fmt(q.eth, 1)}</td><td>${fmt(q.L, 2)}</td></tr>`; }).join('');
}

/* ---------- әлем ---------- */
function drawWorld(f, i) {
  const [c, W, H] = fit($('world'));
  c.fillStyle = col('--floor'); c.fillRect(0, 0, W, H);
  if (!R) { c.fillStyle = col('--mut'); c.font = '600 16px Segoe UI,sans-serif'; c.textAlign = 'center'; c.fillText('«Есептеу» батырмасын басыңыз', W / 2, H / 2); c.textAlign = 'start'; return; }
  const [x0, x1, y0, y1] = view, s = Math.min(W / (x1 - x0), H / (y1 - y0));
  const ox = (W - (x1 - x0) * s) / 2, oy = (H - (y1 - y0) * s) / 2;
  const X = x => ox + (x - x0) * s, Y = y => H - oy - (y - y0) * s;
  const mut = col('--mut'), line = col('--line'), ink = col('--ink'), warn = col('--warn'), cob = col('--cobt');
  // тор
  for (const [st, cc, a] of [[0.1, line, 0.5], [0.5, mut, 0.3]]) {
    c.strokeStyle = cc; c.globalAlpha = a; c.lineWidth = 1; c.beginPath();
    for (let x = Math.ceil(x0 / st) * st; x <= x1; x += st) { c.moveTo(X(x), 0); c.lineTo(X(x), H); }
    for (let y = Math.ceil(y0 / st) * st; y <= y1; y += st) { c.moveTo(0, Y(y)); c.lineTo(W, Y(y)); }
    c.stroke();
  }
  c.globalAlpha = 1; c.fillStyle = mut; c.font = '12px Segoe UI,sans-serif';
  for (let x = Math.ceil(x0 / 0.5) * 0.5; x <= x1; x += 0.5) c.fillText(x.toFixed(1), X(x) + 3, H - 5);
  for (let y = Math.ceil(y0 / 0.5) * 0.5; y <= y1; y += 0.5) c.fillText(y.toFixed(1), 3, Y(y) - 3);
  // робот жадындағы карта (өз бағасы бойынша салынған)
  if (R.mem && layers.mem) {
    const img = memImage(f.t);
    if (img) { const g = R.grid; c.globalAlpha = 0.55; c.imageSmoothingEnabled = false; c.drawImage(img, X(g.org), Y(g.org + g.ny * g.res), g.nx * g.res * s, g.ny * g.res * s); c.globalAlpha = 1; }
  }
  // кедергілер
  if (R.world) {
    c.fillStyle = col('--wall');
    for (const r of R.world.rects) c.fillRect(X(r[0]), Y(r[3]), (r[2] - r[0]) * s, (r[3] - r[1]) * s);
    for (const q of R.world.circles) { c.beginPath(); c.arc(X(q[0]), Y(q[1]), q[2] * s, 0, 7); c.fill(); }
  }
  if (R.planned) { c.strokeStyle = mut; c.setLineDash([6, 6]); c.lineWidth = 1.5; c.beginPath(); R.planned.forEach((p, k) => k ? c.lineTo(X(p[0]), Y(p[1])) : c.moveTo(X(p[0]), Y(p[1]))); c.stroke(); c.setLineDash([]); }
  if (R.waypoints) {
    c.font = '600 11px Segoe UI,sans-serif'; c.textAlign = 'center';
    R.waypoints.forEach((p, k) => {
      const done = f.gi !== undefined && k < f.gi, cur = f.gi === k;
      c.fillStyle = done ? col('--hyb') : cur ? cob : 'rgba(120,130,150,.35)';
      c.beginPath(); c.arc(X(p[0]), Y(p[1]), 9, 0, 7); c.fill();
      c.fillStyle = done || cur ? '#fff' : ink; c.fillText(k + 1, X(p[0]), Y(p[1]) + 4);
    });
    c.textAlign = 'start';
  }
  if (R.goal) {
    const gx = X(R.goal[0]), gy = Y(R.goal[1]);
    c.strokeStyle = warn; c.lineWidth = 2; c.beginPath(); c.arc(gx, gy, 0.3 * s, 0, 7); c.setLineDash([4, 4]); c.stroke(); c.setLineDash([]);
    c.fillStyle = warn; c.beginPath(); c.moveTo(gx, gy); c.lineTo(gx, gy - 28); c.lineTo(gx + 18, gy - 22); c.lineTo(gx, gy - 16); c.fill();
    c.strokeStyle = ink; c.lineWidth = 2; c.beginPath(); c.moveTo(gx, gy); c.lineTo(gx, gy - 28); c.stroke();
  }
  if (R.start) { c.strokeStyle = ink; c.lineWidth = 1.5; c.beginPath(); c.arc(X(R.start[0]), Y(R.start[1]), 6, 0, 7); c.stroke(); }
  // VL53L0X конустары
  if (f.tof && layers.cone) {
    const fov = R.tof.fov;
    R.sensors.forEach(([sx, sy, sa], k) => {
      const [r, hit] = f.tof[k], th = f.tr[2];
      const ox = f.tr[0] + Math.cos(th) * sx - Math.sin(th) * sy, oy = f.tr[1] + Math.sin(th) * sx + Math.cos(th) * sy, a = th + sa;
      c.fillStyle = hit ? 'rgba(232,89,12,.22)' : 'rgba(232,89,12,.08)';
      c.beginPath(); c.moveTo(X(ox), Y(oy));
      for (let q = -fov / 2; q <= fov / 2 + 1e-6; q += fov / 12) c.lineTo(X(ox + r * Math.cos(a + q)), Y(oy + r * Math.sin(a + q)));
      c.closePath(); c.fill();
      if (hit) { c.strokeStyle = '#e8590c'; c.lineWidth = 3; c.beginPath(); for (let q = -fov / 2, st = 0; q <= fov / 2 + 1e-6; q += fov / 12, st++) { const px = X(ox + r * Math.cos(a + q)), py = Y(oy + r * Math.sin(a + q)); st ? c.lineTo(px, py) : c.moveTo(px, py); } c.stroke(); }
    });
  }
  // қозғалатын кедергілер
  if (f.mv) {
    const nf = R.frames[Math.min(R.frames.length - 1, i + 1)];
    f.mv.forEach((m, k) => {
      const r = R.movers_r[k] * s;
      c.fillStyle = warn; c.globalAlpha = 0.9; c.beginPath(); c.arc(X(m[0]), Y(m[1]), r, 0, 7); c.fill(); c.globalAlpha = 1;
      c.fillStyle = '#fff'; c.beginPath(); c.arc(X(m[0]), Y(m[1]), r * 0.38, 0, 7); c.fill();
      if (nf && nf.mv) { const dx = nf.mv[k][0] - m[0], dy = nf.mv[k][1] - m[1], L = Math.hypot(dx, dy); if (L > 1e-4) { c.strokeStyle = warn; c.lineWidth = 2; c.beginPath(); c.moveTo(X(m[0]), Y(m[1])); c.lineTo(X(m[0] + dx / L * 0.28), Y(m[1] + dy / L * 0.28)); c.stroke(); } }
    });
  }
  if (f.trk && layers.trk) {
    c.strokeStyle = ink; c.lineWidth = 1.2;
    for (const t of f.trk) {
      c.setLineDash([3, 3]); c.beginPath(); c.arc(X(t[0]), Y(t[1]), 0.15 * s, 0, 7); c.stroke(); c.setLineDash([]);
      const ex = t[0] + t[2] * 1.5, ey = t[1] + t[3] * 1.5;
      c.beginPath(); c.moveTo(X(t[0]), Y(t[1])); c.lineTo(X(ex), Y(ey)); c.stroke();
      c.beginPath(); c.arc(X(ex), Y(ey), 0.15 * s, 0, 7); c.globalAlpha = 0.25; c.stroke(); c.globalAlpha = 1;
    }
  }
  // іздер
  const F = R.frames, tr = [['tru', 'tr', '--tru', 2.6, []], ['odo', 'odo', '--odo', 1.6, []], ['hyb', 'hyb', '--hyb', 1.8, []], ['ins', 'ins', '--ins', 1.6, [7, 5]]];
  for (const [k, key, cc, lw, dash] of tr) {
    if (!show[k]) continue;
    c.strokeStyle = col(cc); c.lineWidth = lw; c.setLineDash(dash); c.beginPath();
    const st = Math.max(1, Math.floor(i / 1500));
    for (let j = 0; j <= i; j += st) { const p = F[j][key]; j ? c.lineTo(X(p[0]), Y(p[1])) : c.moveTo(X(p[0]), Y(p[1])); }
    const p = F[i][key]; c.lineTo(X(p[0]), Y(p[1]));
    c.stroke(); c.setLineDash([]);
  }
  if (f.traj && layers.traj) { c.strokeStyle = cob; c.lineWidth = 3; c.globalAlpha = 0.7; c.setLineDash([8, 5]); c.beginPath(); f.traj.forEach((p, k) => k ? c.lineTo(X(p[0]), Y(p[1])) : c.moveTo(X(p[0]), Y(p[1]))); c.stroke(); c.setLineDash([]); c.globalAlpha = 1; }
  if (layers.ghost) for (const m of METHODS) {
    if (!show[m.k]) continue; const q = f[m.k];
    c.save(); c.translate(X(q[0]), Y(q[1])); c.rotate(-q[2]); c.fillStyle = col(m.c);
    c.beginPath(); c.moveTo(11, 0); c.lineTo(-7, 6); c.lineTo(-7, -6); c.closePath(); c.fill(); c.restore();
  }
  c.save(); c.translate(X(f.tr[0]), Y(f.tr[1])); c.rotate(-f.tr[2]); c.scale(1, -1);
  c.fillStyle = 'rgba(0,0,0,.16)'; c.fillRect(-0.045 * s, -0.08 * s, 0.24 * s, 0.17 * s);
  drawRobot(c, s, f.al, f.ar, R.sensors); c.restore();
  if (f.cl !== undefined && f.cl <= 0.001) { c.strokeStyle = warn; c.lineWidth = 3; c.beginPath(); c.arc(X(f.tr[0]), Y(f.tr[1]), 0.2 * s, 0, 7); c.stroke(); }
  let hud = `t = <b>${f.t.toFixed(1)} с</b> · ${esc(R.scen_title)}<br>Нақты орын: x ${f.tr[0].toFixed(2)}, y ${f.tr[1].toFixed(2)}, θ ${(f.tr[2] / D2R).toFixed(0)}°`;
  if (f.st) hud += `<br>Күйі: <b>${STATE_KK[f.st] || f.st}</b>`;
  if (f.tof) { const fr = f.tof[(f.tof.length - 1) >> 1]; hud += ` · VL53L0X: <b>${fr[1] ? fr[0].toFixed(2) + ' м' : '> 2 м'}</b>`; }
  if (f.risk !== undefined) hud += `<br>Қауіп R: <b style="color:${f.risk === 2 ? 'var(--warn)' : f.risk === 1 ? 'var(--ins)' : 'var(--hyb)'}">${RISK_KK[f.risk]}</b> · TTC ${f.ttc == null ? '—' : f.ttc.toFixed(1) + ' с'} · CPA ${f.cpa == null ? '—' : f.cpa.toFixed(2) + ' м'}`;
  if (f.gi !== undefined && R.waypoints) hud += ` · нүкте ${Math.min(f.gi + 1, R.waypoints.length)}/${R.waypoints.length}`;
  $('hud').innerHTML = hud;
}

/* ---------- сенсорлар ---------- */
function drawSensors(f) {
  const [c, W, H] = fit($('enc'));
  c.clearRect(0, 0, W, H);
  const Rr = Math.min(H * 0.34, W * 0.16), N = 20;
  if (f.el !== prevEnc[0]) flash[0] = 4; if (f.er !== prevEnc[1]) flash[1] = 4;
  prevEnc = [f.el, f.er];
  [[W * 0.27, f.al, flash[0], 'Сол', f.el], [W * 0.73, f.ar, flash[1], 'Оң', f.er]].forEach(([cx, ang, fl, name, cnt]) => {
    const cy = H * 0.44;
    c.fillStyle = '#1b1e24'; c.beginPath(); c.arc(cx, cy, Rr, 0, 7); c.fill(); c.fillStyle = col('--zone');
    for (let k = 0; k < N; k++) { c.save(); c.translate(cx, cy); c.rotate(-ang + k * 2 * Math.PI / N); c.fillRect(Rr * 0.62, -Rr * 0.06, Rr * 0.28, Rr * 0.12); c.restore(); }
    c.fillStyle = '#d9dde6'; c.beginPath(); c.arc(cx, cy, Rr * 0.18, 0, 7); c.fill();
    c.fillStyle = fl > 0 ? '#e8590c' : '#2a5db0'; c.fillRect(cx - Rr * 0.22, cy - Rr * 1.14, Rr * 0.44, Rr * 0.36);
    c.fillStyle = col('--ink'); c.font = '600 13px Segoe UI,sans-serif'; c.textAlign = 'center'; c.fillText(`${name}: ${cnt} имп.`, cx, H - 4); c.textAlign = 'start';
  });
  flash = flash.map(v => Math.max(0, v - 1));
  $('imu').innerHTML = `<div>Гироскоп ω<sub>g</sub><b>${f.gz.toFixed(3)} рад/с</b></div><div>Нақты ω<b>${f.w.toFixed(3)} рад/с</b></div><div>Акселерометр a<b>${f.af.toFixed(2)} м/с²</b></div><div>INS жылдамдығы<b>${f.v.toFixed(3)} м/с</b></div>`;
  // VL53L0X: роботтың үстінен, алдыңғы жақ жоғары қарайды
  const [r2, W2, H2] = fit($('radar'));
  r2.clearRect(0, 0, W2, H2);
  const cx = W2 / 2, cy = H2 - 22, sc = (H2 - 40) / 2.0;
  r2.strokeStyle = col('--line'); r2.lineWidth = 1; r2.fillStyle = col('--mut'); r2.font = '11px Segoe UI,sans-serif';
  for (let rr = 0.5; rr <= 2.0; rr += 0.5) { r2.beginPath(); r2.arc(cx, cy, rr * sc, Math.PI, 2 * Math.PI); r2.stroke(); r2.fillText(rr.toFixed(1) + ' м', cx + rr * sc - 22, cy + 14); }
  if (!f.tof) { r2.fillStyle = col('--mut'); r2.font = '14px Segoe UI,sans-serif'; r2.textAlign = 'center'; r2.fillText('1-симуляцияда VL53L0X қолданылмайды', cx, H2 / 2); r2.textAlign = 'start'; return; }
  const fov = R.tof.fov, dyn = f.risk !== undefined && f.risk > 0;
  R.sensors.forEach(([sx, sy, sa], k) => {
    const [r, hit] = f.tof[k], base = -Math.PI / 2 - sa;
    r2.fillStyle = hit ? (dyn && k === (R.sensors.length - 1) >> 1 ? 'rgba(209,41,26,.3)' : 'rgba(232,89,12,.3)') : 'rgba(232,89,12,.1)';
    r2.beginPath(); r2.moveTo(cx, cy); r2.arc(cx, cy, Math.min(2, r) * sc, base - fov / 2, base + fov / 2); r2.closePath(); r2.fill();
    if (hit) { r2.strokeStyle = '#e8590c'; r2.lineWidth = 3; r2.beginPath(); r2.arc(cx, cy, r * sc, base - fov / 2, base + fov / 2); r2.stroke(); }
    const tx = cx + Math.cos(base) * Math.min(1.75, r + 0.12) * sc, ty = cy + Math.sin(base) * Math.min(1.75, r + 0.12) * sc;
    r2.fillStyle = col('--ink'); r2.font = '600 13px Segoe UI,sans-serif'; r2.textAlign = 'center'; r2.fillText(hit ? r.toFixed(2) + ' м' : '> 2 м', tx, ty); r2.textAlign = 'start';
  });
  r2.fillStyle = col('--cobt'); r2.beginPath(); r2.moveTo(cx, cy - 10); r2.lineTo(cx - 7, cy + 6); r2.lineTo(cx + 7, cy + 6); r2.fill();
}

/* ---------- графиктер ---------- */
function nice(a, b, n) { const r = (b - a) / n, p = 10 ** Math.floor(Math.log10(r || 1)), q = r / p, st = (q < 1.5 ? 1 : q < 3 ? 2 : q < 7 ? 5 : 10) * p, o = []; for (let v = Math.ceil(a / st) * st; v <= b + 1e-9; v += st) o.push(+v.toFixed(6)); return o; }
function chart(id, xs, sets, o) {
  const [c, W, H] = fit($(id)), m = { l: 46, r: 10, t: 8, b: 22 };
  c.clearRect(0, 0, W, H);
  if (!xs || xs.length < 2) return;
  const xa = xs[0], xb = xs[xs.length - 1] || 1;
  const all = sets.flatMap(s => s.y.filter(v => v !== null && isFinite(v)));
  let ya, yb;
  if (o.log) { ya = o.ymin ?? -3; yb = Math.max(ya + 1, Math.ceil(Math.log10(Math.max(1e-3, ...all)))); }
  else { ya = o.ymin ?? Math.min(0, ...all); yb = o.ymax ?? Math.max(ya + 1e-3, ...all); const pd = (yb - ya) * 0.08; if (o.ymax === undefined) yb += pd; if (o.ymin === undefined && ya < 0) ya -= pd; }
  const X = x => m.l + (x - xa) / (xb - xa) * (W - m.l - m.r);
  const Y = y => { const v = o.log ? Math.log10(Math.max(1e-3, y)) : y; return H - m.b - (v - ya) / (yb - ya) * (H - m.t - m.b); };
  if (o.bands) for (const [t0, t1, cc] of o.bands) { c.fillStyle = cc; c.fillRect(X(t0), m.t, X(t1) - X(t0), H - m.t - m.b); }
  c.strokeStyle = col('--line'); c.fillStyle = col('--mut'); c.font = '11px Segoe UI,sans-serif'; c.lineWidth = 1;
  const yt = o.log ? Array.from({ length: yb - ya + 1 }, (_, k) => 10 ** (ya + k)) : nice(ya, yb, 4);
  for (const v of yt) { const y = Y(v); c.beginPath(); c.moveTo(m.l, y); c.lineTo(W - m.r, y); c.stroke(); c.fillText(o.log ? (v >= 1 ? v.toFixed(0) : String(+v.toPrecision(1))) : +v.toFixed(3), 3, y + 4); }
  for (const v of nice(xa, xb, W < 420 ? 3 : 6)) c.fillText(v + ' с', X(v) - 8, H - 5);
  if (o.hlines) for (const [v, cc] of o.hlines) { c.strokeStyle = cc; c.setLineDash([3, 4]); c.beginPath(); c.moveTo(m.l, Y(v)); c.lineTo(W - m.r, Y(v)); c.stroke(); c.setLineDash([]); }
  if (o.zero) { c.strokeStyle = col('--warn'); c.setLineDash([4, 3]); c.beginPath(); c.moveTo(m.l, Y(0)); c.lineTo(W - m.r, Y(0)); c.stroke(); c.setLineDash([]); }
  for (const s of sets) {
    const st = Math.max(1, Math.ceil(xs.length / 1000));
    c.strokeStyle = s.c; c.lineWidth = s.w || 1.6; c.setLineDash(s.dash || []); c.beginPath(); let started = false;
    for (let k = 0; k < xs.length; k += st) { const v = s.y[k]; if (v === null || !isFinite(v)) continue; const x = X(xs[k]), y = Y(v); started ? c.lineTo(x, y) : c.moveTo(x, y); started = true; }
    c.stroke(); c.setLineDash([]);
  }
  if (o.cursor !== undefined) { c.strokeStyle = col('--ink'); c.globalAlpha = 0.6; c.beginPath(); c.moveTo(X(o.cursor), m.t); c.lineTo(X(o.cursor), H - m.b); c.stroke(); c.globalAlpha = 1; }
  if (o.labels) { let lx = m.l + 6; c.font = '600 11px Segoe UI,sans-serif'; for (const s of sets) { c.fillStyle = s.c; c.fillText(s.label, lx, m.t + 12); lx += c.measureText(s.label).width + 14; } }
}
function drawCharts(f) {
  const t = series.t, bands = [], ev = R.events;
  if (ev.slip) bands.push([ev.slip.t0, ev.slip.t1, 'rgba(232,89,12,.13)']);
  if (ev.dropout) bands.push([ev.dropout.t0, ev.dropout.t1, 'rgba(18,64,224,.13)']);
  chart('chE', t, METHODS.map(m => ({ y: series[m.k], c: col(m.c), dash: m.k === 'ins' ? [6, 4] : [], label: m.n })), { log: true, bands, cursor: f.t, labels: true });
  if (R.mode === 'path') {
    $('ch2T').textContent = 'Бағдар бұрышының қатесі, °';
    chart('chC', t, [{ y: series.tho, c: col('--odo'), label: 'Одометрия' }, { y: series.thg, c: col('--hyb'), w: 2, label: 'Гироскоп' }], { ymin: 0, bands, cursor: f.t, labels: true });
  } else if (R.mode === 'dynamic') {
    $('ch2T').textContent = 'TTC, с және CPA, м (10.2)–(10.3): шектер T_th = 2 с, d_safe = 0.55 м';
    chart('chC', t, [{ y: series.ttc, c: col('--warn'), w: 2, label: 'TTC' }, { y: series.cpa, c: col('--cobt'), w: 2, label: 'CPA' }, { y: series.cl, c: col('--hyb'), w: 1, label: 'нақты d' }], { ymin: 0, ymax: 6, cursor: f.t, labels: true, hlines: [[2, col('--warn')], [0.55, col('--cobt')]] });
  } else {
    $('ch2T').textContent = 'VL53L0X өлшеуі және кедергіге дейінгі нақты қашықтық, м';
    chart('chC', t, [{ y: series.front, c: '#e8590c', w: 1.6, label: 'VL53L0X (алдыңғы)' }, { y: series.cl, c: col('--hyb'), w: 2, label: 'нақты d(t)' }], { ymin: 0, ymax: 2.1, cursor: f.t, zero: true, labels: true });
  }
  chart('chV', t, [{ y: series.v, c: col('--cobt'), label: 'v, м/с' }, { y: series.w, c: col('--ins'), w: 1.2, label: 'ω, рад/с' }], { cursor: f.t, labels: true });
  if (R.map) {
    const I = R.map.iou, ti = I.map(q => q.t);
    chart('chI', ti, [{ y: I.map(q => q.tru), c: col('--tru'), w: 2, label: 'Нақты' }, { y: I.map(q => q.hyb), c: col('--hyb'), w: 2, label: 'Біріктірілген' }, { y: I.map(q => q.odo), c: col('--odo'), label: 'Одом.' }, { y: I.map(q => q.ins), c: col('--ins'), dash: [6, 4], label: 'INS' }], { ymin: 0, ymax: 100, cursor: f.t, labels: true });
  }
}

/* ---------- карта ---------- */
function decode(b64) { const s = atob(b64), u = new Uint8Array(s.length); for (let k = 0; k < s.length; k++) u[k] = s.charCodeAt(k); return u; }
function mapImage(key, b64, nx, ny) {
  if (mapCache.has(key)) return mapCache.get(key);
  const u = decode(b64), cv = document.createElement('canvas'); cv.width = nx; cv.height = ny;
  const cx = cv.getContext('2d'), im = cx.createImageData(nx, ny);
  for (let y = 0; y < ny; y++) for (let x = 0; x < nx; x++) {
    const v = u[y * nx + x], o = ((ny - 1 - y) * nx + x) * 4;
    let g; if (v > 116 && v < 140) g = 214; else g = 255 - v;          // белгісіз = ашық сұр
    const occ = v >= 140;
    im.data[o] = occ ? g * 0.9 : g; im.data[o + 1] = occ ? g * 0.92 : g; im.data[o + 2] = occ ? g : g; im.data[o + 3] = 255;
  }
  cx.putImageData(im, 0, 0);
  if (mapCache.size > 60) mapCache.delete(mapCache.keys().next().value);
  mapCache.set(key, cv); return cv;
}
let memImg = null, memKey = -1;
function memImage(t) {
  const S = R.mem.snaps; if (!S.length) return null;
  let k = 0; while (k + 1 < S.length && S[k + 1].t <= t) k++;
  const last = t >= R.frames[R.frames.length - 1].t - 0.01, key = last ? -2 : k;
  if (key === memKey && memImg) return memImg;
  const u = decode(last ? R.mem.final : S[k].g), g = R.grid, cv = document.createElement('canvas'); cv.width = g.nx; cv.height = g.ny;
  const cx = cv.getContext('2d'), im = cx.createImageData(g.nx, g.ny);
  for (let y = 0; y < g.ny; y++) for (let x = 0; x < g.nx; x++) {
    const v = u[y * g.nx + x], o = ((g.ny - 1 - y) * g.nx + x) * 4;
    if (v >= 150) { im.data[o] = 18; im.data[o + 1] = 64; im.data[o + 2] = 224; im.data[o + 3] = 230; }       // бос емес
    else if (v <= 105) { im.data[o] = 120; im.data[o + 1] = 200; im.data[o + 2] = 160; im.data[o + 3] = 70; } // бос
  }
  cx.putImageData(im, 0, 0); memImg = cv; memKey = key; return cv;
}
function drawMap(f) {
  if (!R.map) return;
  const [c, W, H] = fit($('mapcv')), M = Object.assign({}, R.map, R.grid);
  c.fillStyle = '#f2f3f6'; c.fillRect(0, 0, W, H);
  let k = 0; while (k + 1 < M.snaps.length && M.snaps[k + 1].t <= f.t) k++;
  const last = f.t >= R.frames[R.frames.length - 1].t - 0.01;
  const b64 = last ? M.final[mapSrc] : M.snaps[k][mapSrc];
  const img = mapImage((last ? 'f' : k) + mapSrc, b64, M.nx, M.ny);
  const wx = M.nx * M.res, wy = M.ny * M.res, s = Math.min(W / wx, H / wy), ox = (W - wx * s) / 2, oy = (H - wy * s) / 2;
  c.imageSmoothingEnabled = false; c.drawImage(img, ox, oy, wx * s, wy * s);
  const X = x => ox + (x - M.org) * s, Y = y => oy + wy * s - (y - M.org) * s;
  if ($('gtOv').checked && R.world) {
    c.strokeStyle = 'rgba(209,41,26,.75)'; c.lineWidth = 1.2;
    for (const r of R.world.rects) c.strokeRect(X(r[0]), Y(r[3]), (r[2] - r[0]) * s, (r[3] - r[1]) * s);
    for (const q of R.world.circles) { c.beginPath(); c.arc(X(q[0]), Y(q[1]), q[2] * s, 0, 7); c.stroke(); }
  }
  const p = mapSrc === 'tru' ? f.tr : f[mapSrc];
  c.save(); c.translate(X(p[0]), Y(p[1])); c.rotate(-p[2]); c.fillStyle = col('--cob'); c.beginPath(); c.moveTo(12, 0); c.lineTo(-8, 7); c.lineTo(-8, -7); c.fill(); c.restore();
  const iv = M.iou[Math.min(M.iou.length - 1, k)];
  c.fillStyle = 'rgba(255,255,255,.9)'; c.fillRect(8, 8, 196, 26); c.fillStyle = '#0b0d12'; c.font = '600 13px Segoe UI,sans-serif';
  c.fillText(`IoU = ${(last ? R.metrics.iou[mapSrc] : iv[mapSrc]).toFixed(1)} %   t = ${f.t.toFixed(0)} с`, 14, 26);
}

/* ---------- ойнату ---------- */
function updPlay() { $('bPlay').innerHTML = playing ? '<svg viewBox="0 0 24 24"><path d="M8 5v14M16 5v14"/></svg>' : '<svg viewBox="0 0 24 24"><path d="M7 4v16l13-8z"/></svg>'; $('bPlay').setAttribute('aria-label', playing ? 'Пауза' : 'Ойнату'); }
let last = 0, fr = 0;
function frame(ts) {
  const dt = Math.min(0.05, last ? (ts - last) / 1000 : 0); last = ts; fr++;
  if (R && playing) {
    fi += dt * speed / 0.05;
    if (fi >= R.frames.length - 1) { fi = R.frames.length - 1; playing = false; updPlay(); }
  }
  render(fr % 4 === 0 || !playing);
  requestAnimationFrame(frame);
}
let lastDrawn = -1;
function render(full) {
  if (drawing || (!R && mode === 'path' && $('path').value === 'custom')) { drawDrawing(); return; }
  if (!R) { drawWorld(null); return; }
  const i = Math.round(fi), f = R.frames[i];
  if (i === lastDrawn && !full) return;
  lastDrawn = i;
  drawWorld(f, i); drawSensors(f);
  if (full) { drawCharts(f); drawMap(f); }
  $('scrub').value = i;
  $('tm').textContent = `${f.t.toFixed(1)} / ${R.frames[R.frames.length - 1].t.toFixed(1)} с`;
}

/* ---------- басқару элементтері ---------- */
function setMode(m) {
  mode = m;
  for (const b of $('modes').children) b.setAttribute('aria-pressed', b.dataset.mode === m);
  $('modeTitle').textContent = MODE_INFO[m].t; $('modeNote').textContent = MODE_INFO[m].note;
  $('pathOpts').style.display = m === 'path' ? '' : 'none';
  $('navOpts').hidden = m === 'path';
  $('layers').style.display = m === 'path' ? 'none' : '';
  if (m !== 'path') setDrawing(false);
  if (m === 'path' && $('path').value === 'custom' && !customPts.length) { R = null; setDrawing(true); return; }
  runSim();
}

/* ---------- траекторияны сызу ---------- */
function setDrawing(on) {
  drawing = on;
  $('bDraw').querySelector('span').textContent = on ? 'Сызуды аяқтау және іске қосу' : 'Траекторияны сызу';
  $('drawNote').hidden = !on;
  if (on) { playing = false; updPlay(); }
  render(true);
}
function drawTransform() {
  const cv = $('world'), W = cv.clientWidth, H = cv.clientHeight, [x0, x1, y0, y1] = drawView;
  const s = Math.min(W / (x1 - x0), H / (y1 - y0)), ox = (W - (x1 - x0) * s) / 2, oy = (H - (y1 - y0) * s) / 2;
  return { s, X: x => ox + (x - x0) * s, Y: y => H - oy - (y - y0) * s, iX: px => x0 + (px - ox) / s, iY: py => y0 + (H - oy - py) / s };
}
function drawDrawing() {
  const [c, W, H] = fit($('world')), T = drawTransform();
  c.fillStyle = col('--floor'); c.fillRect(0, 0, W, H);
  const [x0, x1, y0, y1] = drawView;
  for (const [st, a] of [[0.1, 0.45], [0.5, 0.9]]) {
    c.strokeStyle = col('--line'); c.globalAlpha = a; c.beginPath();
    for (let x = Math.ceil(x0 / st) * st; x <= x1; x += st) { c.moveTo(T.X(x), 0); c.lineTo(T.X(x), H); }
    for (let y = Math.ceil(y0 / st) * st; y <= y1; y += st) { c.moveTo(0, T.Y(y)); c.lineTo(W, T.Y(y)); }
    c.stroke();
  }
  c.globalAlpha = 1; c.fillStyle = col('--mut'); c.font = '12px Segoe UI,sans-serif';
  for (let x = Math.ceil(x0 / 0.5) * 0.5; x <= x1; x += 0.5) c.fillText(x.toFixed(1) + ' м', T.X(x) + 3, H - 5);
  for (let y = Math.ceil(y0 / 0.5) * 0.5; y <= y1; y += 0.5) c.fillText(y.toFixed(1), 3, T.Y(y) - 3);
  const pts = [[0, 0], ...customPts];
  c.strokeStyle = col('--cobt'); c.lineWidth = 3; c.beginPath(); pts.forEach((p, k) => k ? c.lineTo(T.X(p[0]), T.Y(p[1])) : c.moveTo(T.X(p[0]), T.Y(p[1]))); c.stroke();
  c.fillStyle = col('--cobt'); for (const p of customPts) { c.beginPath(); c.arc(T.X(p[0]), T.Y(p[1]), 3, 0, 7); c.fill(); }
  c.save(); c.translate(T.X(0), T.Y(0)); c.scale(1, -1); drawRobot(c, T.s, 0, 0, null); c.restore();
  $('hud').innerHTML = (drawing ? `<b>Сызу режимі</b>: ${customPts.length} нүкте · ұзындығы ${pathLen(pts).toFixed(2)} м` : `Сызылған траектория: ${pathLen(pts).toFixed(2)} м`) + '<br>Робот (0, 0) нүктесінен бастайды, алға (+x) қарайды';
}
const pathLen = P => P.slice(1).reduce((a, p, k) => a + Math.hypot(p[0] - P[k][0], p[1] - P[k][1]), 0);
function addPoint(e) {
  const r = $('world').getBoundingClientRect(), T = drawTransform();
  const x = +T.iX(e.clientX - r.left).toFixed(3), y = +T.iY(e.clientY - r.top).toFixed(3);
  const last = customPts.length ? customPts[customPts.length - 1] : [0, 0];
  if (Math.hypot(x - last[0], y - last[1]) < (dragging ? 0.08 : 0.04) || customPts.length >= 400) return;
  customPts.push([x, y]); drawDrawing();
}
$('world').addEventListener('pointerdown', e => { if (!drawing) return; e.preventDefault(); dragging = false; addPoint(e); dragging = true; $('world').setPointerCapture(e.pointerId); });
$('world').addEventListener('pointermove', e => { if (drawing && dragging) addPoint(e); });
for (const ev of ['pointerup', 'pointercancel']) $('world').addEventListener(ev, () => { dragging = false; });
$('world').style.touchAction = 'none';
$('bDraw').onclick = () => {
  $('path').value = 'custom'; $('side').disabled = true;          // сызылған жолды міндетті түрде қолдану
  if (drawing && customPts.length) { setDrawing(false); runSim(); } else setDrawing(!drawing);
};
$('bClear').onclick = () => { customPts = []; $('path').value = 'custom'; $('side').disabled = true; setDrawing(true); };
$('modes').onclick = e => { const b = e.target.closest('.mode'); if (b) setMode(b.dataset.mode); };
$('scen').onclick = e => { const b = e.target.closest('button'); if (!b) return; scen = b.dataset.s; for (const x of $('scen').children) x.setAttribute('aria-pressed', x === b); runSim(); };
$('mapsrc').onclick = e => { const b = e.target.closest('button'); if (!b) return; mapSrc = b.dataset.k; for (const x of $('mapsrc').children) x.setAttribute('aria-pressed', x === b); render(true); };
$('bRun').onclick = runSim;
$('path').onchange = () => {
  const custom = $('path').value === 'custom';
  $('side').disabled = custom;
  if (custom && !customPts.length) { R = null; setDrawing(true); } else { setDrawing(false); runSim(); }
};
$('side').onchange = runSim; $('sensors').onchange = runSim;
$('bPlay').onclick = () => { if (!R) return; if (fi >= R.frames.length - 1) fi = 0; playing = !playing; updPlay(); };
$('bRestart').onclick = () => { fi = 0; prevEnc = [0, 0]; playing = true; updPlay(); };
$('scrub').oninput = e => { fi = +e.target.value; render(true); };
$('speed').onchange = e => { speed = +e.target.value; };
$('gtOv').onchange = () => render(true);
$('layers').onchange = e => { layers[e.target.dataset.l] = e.target.checked; render(true); };
$('legend').innerHTML = [['tru', 'Нақты траектория', '--tru'], ...METHODS.map(m => [m.k, m.n, m.c])].map(([k, n, c]) =>
  `<label><input type="checkbox" data-k="${k}" checked><span class="sw" style="background:var(${c})"></span>${n}</label>`).join('') +
  '<span class="note" style="margin:0">Үшбұрыштар: әр әдіс есептеген орын · көк үзік сызық: A* жоспарлаған жол · көк ұяшықтар: робот жадындағы кедергілер</span>';
$('legend').onchange = e => { show[e.target.dataset.k] = e.target.checked; render(true); };
addEventListener('keydown', e => { if (e.code === 'Space' && !/INPUT|SELECT|BUTTON/.test(document.activeElement.tagName)) { e.preventDefault(); $('bPlay').click(); } });

/* ---------- эксперимент ---------- */
const BCOLS = {
  path: [['RMSE, м', 'RMSE', 3], ['MAE, м', 'MAE', 3], ['e_g, м', 'eg', 3], ['e_θ, °', 'eth', 1], ['L, м', 'L', 2], ['Дрейф, %', 'drift', 2]],
  nav: [['R_s, %', 'success', 0], ['e_g мақсат, м', 'e_goal', 3], ['T_m, с', 'T_m', 1], ['L, м', 'L_true', 2], ['η_L, %', 'eta', 0], ['d_min, м', 'dmin', 3], ['N_c', 'Nc', 1], ['Тірелу', 'bumps', 1], ['t_p, мс', 'plan_ms', 1], ['RMSE біріктір., м', 'hyb.RMSE', 3]],
  mapping: [['IoU нақты, %', 'iou.tru', 1], ['IoU біріктір., %', 'iou.hyb', 1], ['IoU одом., %', 'iou.odo', 1], ['IoU INS, %', 'iou.ins', 1], ['IoU ±1 біріктір., %', 'iou_tol.hyb', 1], ['Зерттелген, %', 'explored', 1], ['Нүктелер', 'wp_done', 1], ['RMSE біріктір., м', 'hyb.RMSE', 3], ['N_c', 'Nc', 1]] };
const SHORT = { odo: 'Одом.', ins: 'INS', hyb: 'Біріктір.' };
const ST = a => { const v = a.filter(x => x !== null && x !== undefined && isFinite(x)); if (!v.length) return [NaN, NaN]; const mu = v.reduce((s, x) => s + x, 0) / v.length; return [mu, Math.sqrt(v.reduce((s, x) => s + (x - mu) ** 2, 0) / v.length)]; };
let batchCsv = '';
$('bBatch').onclick = async () => {
  const bm = $('bMode').value, runs = Math.max(1, Math.min(30, +$('runs').value || 5));
  $('bBatch').disabled = true; $('prog').style.width = '0%'; $('bstat').textContent = 'Python есептеп жатыр...';
  try {
    const res = await callPy('batch', { mode: bm, runs, path: 'square', side: 1.0, n_sensors: +$('bSens').value === 3 ? 3 : 1, algo: 'astar' }, j => {
      $('prog').style.width = (j.done / j.total * 100) + '%';
      $('bstat').textContent = `Есептелді: ${j.done} / ${j.total} жүріс (${j.cur})`;
    });
    const j = { result: res };
    renderBatch(bm, runs, j.result);
  } catch (e) { $('bstat').innerHTML = `<span class="err">Қате: ${esc(e.message)}</span>`; }
  $('bBatch').disabled = false;
};
function renderBatch(bm, runs, res) {
  const T = { S1: 'S1 қалыпты', S2: 'S2 сенсор қатесі', S3: 'S3 сигнал жоғалуы' };
  let head, rows = '', csv = [];
  if (bm === 'path') {
    const C = BCOLS.path; head = `<tr><th>Сценарий / әдіс</th>${C.map(c => `<th>${c[0]}</th>`).join('')}</tr>`;
    csv.push('Сценарий,Әдіс,' + C.map(c => c[0] + ',std').join(','));
    for (const sc in res) for (const m of METHODS) {
      const cells = C.map(([, k, d]) => { const [mu, sd] = ST(res[sc].map(r => r[m.k][k])); return [mu, sd, d]; });
      rows += `<tr><td data-l="Әдіс"><b>${sc}</b> · <span class="dot" style="background:var(${m.c})"></span>${m.n}</td>${cells.map(([mu, sd, d], q) => `<td data-l="${C[q][0]}">${fmt(mu, d)} ± ${fmt(sd, d)}</td>`).join('')}</tr>`;
      csv.push(`${sc},${m.n},` + cells.map(([mu, sd, d]) => `${fmt(mu, d)},${fmt(sd, d)}`).join(','));
    }
  } else {
    const C = bm === 'mapping' ? BCOLS.mapping : BCOLS.nav;
    head = `<tr><th>Сценарий</th>${C.map(c => `<th>${c[0]}</th>`).join('')}</tr>`;
    csv.push('Сценарий,' + C.map(c => c[0] + ',std').join(','));
    for (const sc in res) {
      const cells = C.map(([, k, d]) => { const vals = res[sc].map(r => { const v = get(r, k); return typeof v === 'boolean' ? (v ? 100 : 0) : v; }); const [mu, sd] = ST(vals); return [mu, sd, d]; });
      rows += `<tr><td data-l="Сценарий"><b>${T[sc]}</b></td>${cells.map(([mu, sd, d], q) => `<td data-l="${C[q][0]}">${fmt(mu, d)} ± ${fmt(sd, d)}</td>`).join('')}</tr>`;
      csv.push(`${sc},` + cells.map(([mu, sd, d]) => `${fmt(mu, d)},${fmt(sd, d)}`).join(','));
    }
  }
  $('btab').tHead.innerHTML = head; $('btab').tBodies[0].innerHTML = rows; batchCsv = csv.join('\n');
  // диаграммалар
  const groups = bm === 'path' ? [['RMSE, м', 'RMSE', 3], ['Соңғы қате e_g, м', 'eg', 3], ['Дрейф, %', 'drift', 2]].map(([t, k, d]) => [t, METHODS.map(m => [SHORT[m.k], `var(${m.c})`, r => r[m.k][k]]), d])
    : bm === 'mapping' ? [['Карта дәлдігі IoU, %', [['Нақты', 'var(--tru)', r => r.iou.tru], ['Біріктір.', 'var(--hyb)', r => r.iou.hyb], ['Одом.', 'var(--odo)', r => r.iou.odo], ['INS', 'var(--ins)', r => r.iou.ins]], 1], ['Локализация RMSE, м', METHODS.map(m => [SHORT[m.k], `var(${m.c})`, r => r[m.k].RMSE]), 3]]
    : [['Сәтті орындалу R_s, %', [['R_s', 'var(--hyb)', r => r.success ? 100 : 0]], 0], ['Мақсатқа жету қатесі, м', [['e_g', 'var(--warn)', r => r.e_goal]], 3], ['Локализация RMSE, м', METHODS.map(m => [SHORT[m.k], `var(${m.c})`, r => r[m.k].RMSE]), 3], ['Соқтығысу саны N_c', [['N_c', 'var(--warn)', r => r.Nc]], 1]];
  $('bars').innerHTML = groups.map(([title, items, d]) => {
    const vals = []; for (const sc in res) for (const [, , fn] of items) vals.push(ST(res[sc].map(fn))[0]);
    const mx = Math.max(...vals.filter(isFinite), 1e-9); let q = 0, h = `<div class="panel"><h3>${title}</h3>`;
    for (const sc in res) { h += `<div style="margin-top:8px;font-weight:600;font-size:13px">${sc}</div>`; for (const [lab, cc] of items) { const v = vals[q++]; h += `<div class="brow"><span>${lab}</span><div class="b" style="width:${Math.max(1, (isFinite(v) ? v : 0) / mx * 100)}%;background:${cc}"></div><span>${fmt(v, d)}</span></div>`; } }
    return h + '</div>';
  }).join('');
  const mean = (sc, fn) => ST(res[sc].map(fn))[0];
  let txt = `<b>Қорытынды (${runs} жүріс × 3 сценарий).</b> `;
  if (bm === 'path') txt += `Біріктірілген әдістің RMSE мәні: S1 ${fmt(mean('S1', r => r.hyb.RMSE))} м, S2 ${fmt(mean('S2', r => r.hyb.RMSE))} м, S3 ${fmt(mean('S3', r => r.hyb.RMSE))} м. Одометрия S3-те ${fmt(mean('S3', r => r.odo.RMSE))} м-ге дейін нашарлайды, себебі тайғанау мен энкодер сигналының жоғалуын сезбейді.`;
  else if (bm === 'mapping') txt += `Нақты орынмен салынған картаның IoU мәні ${fmt(mean('S1', r => r.iou.tru), 1)} %, ал робот өз бағасымен салған картада S1-де ${fmt(mean('S1', r => r.iou.hyb), 1)} %, S2-де ${fmt(mean('S2', r => r.iou.hyb), 1)} %. Локализация қатесі картаны тікелей бұзады, сондықтан ұзақ картографиялауға SLAM (жабық цикл) керек.`;
  else txt += `Сәтті орындалу үлесі: S1 ${fmt(mean('S1', r => r.success ? 100 : 0), 0)} %, S2 ${fmt(mean('S2', r => r.success ? 100 : 0), 0)} %, S3 ${fmt(mean('S3', r => r.success ? 100 : 0), 0)} %. Кедергілерді VL53L0X көрсе де, сенсор қателері артқан сайын робот өз орнын қате бағалап, мақсаттан алыс тоқтайды: навигация сапасы локализация дәлдігіне тәуелді. Бір алдыңғы сенсор бүйірді көрмейді, сондықтан қозғалатын кедергілерде 3 сенсорлы нұсқа қауіпсізірек.`;
  $('concl').hidden = false; $('concl').innerHTML = txt;
  $('bstat').textContent = `Аяқталды: ${MODE_INFO[bm].t}, ${runs} жүріс × 3 сценарий.`;
}
$('bBcsv').onclick = () => {
  if (!batchCsv) { $('bstat').textContent = 'Алдымен экспериментті жүргізіңіз.'; return; }
  const ok = () => $('bstat').textContent = 'Кесте көшірілді. Excel-ге қойыңыз.';
  navigator.clipboard?.writeText(batchCsv).then(ok, () => { const ta = document.createElement('textarea'); ta.value = batchCsv; document.body.appendChild(ta); ta.select(); document.execCommand('copy'); ta.remove(); ok(); });
};

/* ---------- робот моделі SVG ---------- */
{
  const k = 1000, parts = PARTS.map(([x, y, l, w, f]) => `<rect x="${x * k}" y="${-(y + w) * k}" width="${l * k}" height="${w * k}" fill="${f}" stroke="#000" stroke-opacity=".5" stroke-width=".6"/>`).join('');
  const lab = [['MPU-9250 (IMU)', 106, -35, 200, 92], ['ESP32 + шилд', 53, 10, 10, -100], ['DC мотор × 4 + LM393', 97, 33, 160, -100], ['L298N', -2, 0, -200, 55], ['Батарея 2×18650', -50, 30, -200, -80], ['Дөңгелек Ø66 мм', -10, -61, -100, 105], ['VL53L0X + SG90 серво', 130, 0, 240, -40]];
  $('rsvg').innerHTML = `<g>${parts}<rect x="142" y="-9" width="13" height="18" fill="#6b2fa3"/><rect x="152" y="-4" width="4" height="8" fill="#111"/><path d="M156 0L330 -42V42Z" fill="rgba(232,89,12,.15)"/><path d="M175 0L158 -10L158 10Z" fill="#fff"/>
   <path d="M-78 -61V61" stroke="var(--warn)" stroke-width="1.4"/><path d="M-78 -61l-4 8h8zM-78 61l-4 -8h8z" fill="var(--warn)"/>
   <text x="-200" y="10" font-size="11" fill="var(--warn)" font-family="Segoe UI,sans-serif"><tspan x="-200" dy="-6">b = 122 мм</tspan><tspan x="-200" dy="14">(тиімді ≈ 200 мм)</tspan></text>
   ${lab.map(([t, x, y, tx, ty]) => `<path d="M${x} ${-y}L${tx} ${ty}" stroke="var(--mut)" stroke-width=".7" fill="none"/><circle cx="${x}" cy="${-y}" r="1.6" fill="var(--ink)"/><text x="${tx + 2}" y="${ty + (ty < 0 ? -3 : 11)}" font-size="11" fill="var(--ink)" font-family="Segoe UI,sans-serif">${t}</text>`).join('')}</g>`;
}

new ResizeObserver(() => render(true)).observe($('world'));
setMode('path');
requestAnimationFrame(frame);
}
