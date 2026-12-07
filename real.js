/* Нақты робот: Web Bluetooth <-> роботтың Python миы (worker.js -> sim/real.py).
   ESP32 20 Гц телеметрия жібереді, Python оны өңдеп, моторларға команда қайтарады.
   «Виртуал робот» дәл сол Python миын MockRobot-пен (виртуал ESP32) іске қосады. */
(() => {
const $ = id => document.getElementById(id);
const SVC = '7a1e0001-5c3b-4d6e-9f10-6e6176726f62';
const TEL = '7a1e0002-5c3b-4d6e-9f10-6e6176726f62';
const CMD = '7a1e0003-5c3b-4d6e-9f10-6e6176726f62';
const NAV = window.NAV;
if (!NAV) return;
const D2R = Math.PI / 180;
const cv = $('rcv');

let src = null;                 // null | 'ble' | 'mock'
let busy = false, queue = [], S = null, dirty = true;
let trail = { hyb: [], odo: [], ins: [], tru: [] }, pts = [], gridImg = null, gridMeta = null, world = null;
const show = { hyb: true, odo: true, ins: true, tru: true, map: true, pts: true };
const view = { cx: 1.3, cy: 0, s: 0 };
let dev = null, cmdChar = null, writing = false, pendingCmd = null, mockTimer = null;
let speed = 70, padDir = null;
const keys = new Set();

const py = args => NAV.callPy('real', args);

/* ---------- журнал ---------- */
const logLines = [];
let lastCmdTxt = '', lastTelT = 0, userDisc = false, reconnecting = false, sawBoot = null;
function rlog(msg, cls) {
  const d = new Date(), ts = d.toTimeString().slice(0, 8);
  logLines.push(ts + '  ' + msg);
  if (logLines.length > 200) logLines.shift();
  const el = $('rlog'), row = document.createElement('div');
  row.textContent = ts + '  ' + msg; if (cls) row.className = cls;
  el.appendChild(row); while (el.children.length > 200) el.firstChild.remove();
  el.scrollTop = el.scrollHeight;
}

/* ---------- Python дайын болғанда ---------- */
const readyIv = setInterval(() => {
  if (!NAV.isReady()) return;
  clearInterval(readyIv);
  $('rbusy').classList.remove('on');
  py({ op: 'radar', on: $('rRadar').checked }).then(apply);
  sendSigns(false);
  sendMotor(false);
}, 300);

/* ---------- датчик белгілері (браузерде сақталады) ---------- */
const SG = { sgL: 'sign_l', sgR: 'sign_r', sgG: 'sign_g', sgA: 'sign_a' };
const MV = { mvL: 'inv_l', mvR: 'inv_r', mvS: 'swap' };
try { const v = JSON.parse(localStorage.getItem('navSigns') || '{}'); for (const id in SG) $(id).checked = !!v[id]; } catch (e) {}
try { const v = JSON.parse(localStorage.getItem('navSigns') || '{}'); for (const id in MV) $(id).checked = !!v[id]; } catch (e) {}
function sendSigns(log) {
  const p = {}, keep = {};
  for (const id in SG) { p[SG[id]] = $(id).checked ? -1 : 1; keep[id] = $(id).checked; }
  for (const id in MV) { p[MV[id]] = $(id).checked ? 1 : 0; keep[id] = $(id).checked; }
  try { localStorage.setItem('navSigns', JSON.stringify(keep)); } catch (e) {}
  py({ op: 'params', p }).then(apply);
  if (log) rlog('Белгілер: сол энк. ' + p.sign_l + ', оң энк. ' + p.sign_r + ', гиро ' + p.sign_g + ', акселерометр ' + p.sign_a);
  if (log) rlog('Моторлар: сол ' + (p.inv_l ? 'кері' : 'қалыпты') + ', оң ' + (p.inv_r ? 'кері' : 'қалыпты') + (p.swap ? ', орны ауысқан' : ''));
}
for (const id in SG) $(id).onchange = () => sendSigns(true);
for (const id in MV) $(id).onchange = () => sendSigns(true);
try { const mv = localStorage.getItem('navMotor'); $('rMotor').value = mv && mv !== 'dc' ? mv : '4wd'; } catch (e) {}
function sendMotor(log) {
  const m = $('rMotor').value;
  try { localStorage.setItem('navMotor', m); } catch (e) {}
  py({ op: 'motor', m }).then(apply);
  if (log) rlog('Мотор түрі: ' + $('rMotor').selectedOptions[0].textContent);
}
$('rMotor').onchange = () => sendMotor(true);

$('rnote').textContent = navigator.bluetooth
  ? 'Bluetooth: Chrome немесе Edge (Windows, macOS, Android). Робот жоқ болса, «Виртуал робот» сол Python кодын тексереді.'
  : 'Бұл браузер Bluetooth-ты қолдамайды (мысалы, iPhone). Компьютерде немесе Android-та Chrome ашыңыз. Виртуал робот осы жерде де жұмыс істейді.';

function setConn(text, kind) {
  $('rconn').textContent = text;
  $('rled').className = 'led' + (kind ? ' ' + kind : '');
  $('rDisc').hidden = !src;
  $('rBle').hidden = src === 'ble';
  $('rMock').hidden = src === 'mock';
}
function clearTrails() { trail = { hyb: [], odo: [], ins: [], tru: [] }; pts = []; gridImg = null; dirty = true; if (typeof errHist !== 'undefined') { errHist = []; errDirty = true; } }

/* ---------- Bluetooth ---------- */
async function connectBle() {
  if (!navigator.bluetooth) { $('rnote').textContent = 'Бұл браузерде Web Bluetooth жоқ. Chrome немесе Edge керек.'; return; }
  try {
    const d = await navigator.bluetooth.requestDevice({ filters: [{ services: [SVC] }, { namePrefix: 'NavRobot' }], optionalServices: [SVC] });
    await stopMock();
    dev = d;
    dev.addEventListener('gattserverdisconnected', onDisc);
    userDisc = false;
    setConn('Қосылуда...', '');
    rlog('Құрылғы таңдалды: ' + (dev.name || 'NavRobot'));
    apply(await py({ op: 'reset' }));
    clearTrails();
    await openGatt();
    src = 'ble';
    setConn('Қосылды: ' + (dev.name || 'NavRobot'), 'on');
  } catch (e) {
    if (e.name !== 'NotFoundError') { $('rnote').textContent = 'Қосылмады: ' + e.message; rlog('Қосылмады: ' + e.message, 'w'); }
    if (src !== 'ble') setConn('Қосылмаған', '');
  }
}
async function openGatt() {
  const gatt = await dev.gatt.connect();
  const svc = await gatt.getPrimaryService(SVC);
  const tel = await svc.getCharacteristic(TEL);
  cmdChar = await svc.getCharacteristic(CMD);
  tel.removeEventListener('characteristicvaluechanged', onTel);
  tel.addEventListener('characteristicvaluechanged', onTel);
  await tel.startNotifications();
  sawBoot = null; lastTelT = performance.now();
  rlog('Bluetooth қосылды, телеметрия күтілуде', 'g');
}
async function onDisc() {
  cmdChar = null; queue = [];
  if (src !== 'ble') return;
  const gap = lastTelT ? ((performance.now() - lastTelT) / 1000).toFixed(1) : '?';
  rlog('Байланыс үзілді. Соңғы команда: ' + (lastCmdTxt || 'жоқ') + '. Соңғы телеметриядан ' + gap + ' с өтті.', 'w');
  apply(await py({ op: 'halt' }));
  if (userDisc || reconnecting) return;
  reconnecting = true;
  setConn('Қайта қосылуда...', '');
  for (let i = 1; i <= 6 && src === 'ble' && !userDisc; i++) {
    await new Promise(r => setTimeout(r, 1200));
    try {
      rlog('Қайта қосылу әрекеті ' + i + '/6');
      await openGatt();
      apply(await py({ op: 'rebase' }));
      setConn('Қосылды: ' + (dev.name || 'NavRobot'), 'on');
      reconnecting = false;
      return;
    } catch (e) { rlog('Әрекет сәтсіз: ' + e.message); }
  }
  reconnecting = false;
  src = null;
  setConn('Байланыс үзілді', '');
  rlog('Қайта қосыла алмады. Робот қосулы ма, батарея зарядталған ба, тексеріңіз.', 'w');
}
function onTel(ev) {
  const v = ev.target.value;
  if (v.byteLength < 20) return;
  lastTelT = performance.now();
  const fl = v.getUint8(17);
  if (sawBoot === null) {
    sawBoot = !!(fl & 32);
    if (sawBoot) rlog('ESP32 жаңа ғана қайта жүктелген (15 с ішінде). Себебі көбіне қуат: моторлар іске қосылғанда кернеу түседі.', 'w');
    else rlog('Телеметрия келіп жатыр', 'g');
  }
  queue.push({
    eL: v.getInt32(0, true), eR: v.getInt32(4, true), g: v.getInt32(8, true) / 1e4,
    ax: v.getInt16(12, true) / 1000, tof: v.getUint16(14, true), ta: v.getUint8(16),
    fl: v.getUint8(17), sd: v.getUint8(18), n: v.getUint8(19), t: performance.now() / 1000 });
  if (queue.length > 40) queue.splice(0, queue.length - 40);
  pump();
}
async function pump() {
  if (busy || !queue.length) return;
  busy = true;
  const tels = queue.splice(0, queue.length);
  try { const out = await py({ op: 'tick', tels }); apply(out); sendCmd(out.cmd); }
  catch (e) { console.error(e); }
  busy = false;
  if (queue.length) pump();
}
async function sendCmd(c) {
  if (src !== 'ble' || !cmdChar) return;
  pendingCmd = new Uint8Array([0xA5, c[0] & 255, c[1] & 255, c[2] & 255, c[3] & 255]);
  const txt = 'мотор ' + c[0] + ' / ' + c[1] + ', серво ' + ['алға', 'радар', 'скан'][c[2]];
  if (txt !== lastCmdTxt) rlog('Команда: ' + txt);
  lastCmdTxt = txt;
  if (writing) return;
  writing = true;
  while (pendingCmd) {
    const b = pendingCmd; pendingCmd = null;
    try { await (cmdChar.writeValueWithoutResponse ? cmdChar.writeValueWithoutResponse(b) : cmdChar.writeValue(b)); }
    catch (e) { rlog('Команда жіберілмеді: ' + e.message, 'w'); break; }
  }
  writing = false;
}
async function disconnect() {
  userDisc = true;
  if (src === 'mock') { await stopMock(); setConn('Қосылмаған', ''); return; }
  rlog('Пайдаланушы ажыратты');
  if (dev && dev.gatt.connected) { await sendCmd([0, 0, 0, 0]); dev.gatt.disconnect(); }
  src = null; setConn('Қосылмаған', '');
}

/* ---------- Виртуал робот ---------- */
async function startMock() {
  if (src === 'ble') await disconnect();
  const out = await py({ op: 'mock_new', seed: 7 });
  clearTrails();
  world = out.world;
  apply(out);
  src = 'mock';
  setConn('Виртуал робот', 'mock');
  $('rrate').textContent = 'симуляция 20 Гц';
  if (!S || !S.wps || !S.wps.length) apply(await py({ op: 'square', s: +$('rSide').value || 1 }));
  clearInterval(mockTimer);
  mockTimer = setInterval(async () => {
    if (busy || src !== 'mock') return;
    busy = true;
    try { apply(await py({ op: 'mock', n: +$('rMockSpeed').value || 1 })); } catch (e) { console.error(e); }
    busy = false;
  }, 50);
}
async function stopMock() {
  if (src !== 'mock') return;
  clearInterval(mockTimer); mockTimer = null;
  src = null; world = null;
  apply(await py({ op: 'mock_off' }));
  $('rrate').textContent = '';
}

/* ---------- Python жауабы ---------- */
function push(a, x, y) {
  const l = a[a.length - 1];
  if (!l || Math.hypot(l[0] - x, l[1] - y) > 0.004) { a.push([x, y]); if (a.length > 6000) a.shift(); }
}
let lastSt = '';
function apply(o) {
  if (!o) return;
  if (o.st !== lastSt) {
    if (lastSt) rlog('Күй: ' + o.stx + (o.st === 'fail' && o.why ? '. ' + o.why : ''), o.st === 'fail' ? 'w' : o.st === 'done' ? 'g' : '');
    lastSt = o.st;
  }
  S = o;
  if (o.t > 0 || o.st !== 'idle') {
    push(trail.hyb, o.x, o.y); push(trail.odo, o.xo, o.yo); push(trail.ins, o.xi, o.yi);
    if (o.truth) push(trail.tru, o.truth.x, o.truth.y);
  }
  if (o.pts) for (const p of o.pts) { pts.push(p); if (pts.length > 4000) pts.shift(); }
  if (o.grid) decodeGrid(o.grid);
  if (o.world) world = o.world;
  if (o.errs && o.errs.length) { for (const e of o.errs) { if (errHist.length && e[0] < errHist[errHist.length - 1][0]) errHist = []; errHist.push(e); } errDirty = true; }
  if (o.runs) { runs = o.runs; renderRuns(); }
  if (o.params && !paramsShown) fillParams(o.params);
  panel();
  metricsPanel();
  dirty = true;
}
function decodeGrid(g) {
  const raw = atob(g.b64), nx = g.nx, ny = g.ny;
  const off = document.createElement('canvas'); off.width = nx; off.height = ny;
  const ctx = off.getContext('2d'), im = ctx.createImageData(nx, ny);
  const occ = hexRgb(NAV.col('--wall')), free = hexRgb(NAV.col('--cobt'));
  for (let j = 0; j < ny; j++) for (let i = 0; i < nx; i++) {
    const p = raw.charCodeAt(j * nx + i) / 255, k = ((ny - 1 - j) * nx + i) * 4;
    if (p > 0.62) { im.data[k] = occ[0]; im.data[k + 1] = occ[1]; im.data[k + 2] = occ[2]; im.data[k + 3] = 140 + 115 * (p - 0.62) / 0.38; }
    else if (p < 0.4) { im.data[k] = free[0]; im.data[k + 1] = free[1]; im.data[k + 2] = free[2]; im.data[k + 3] = 34; }
  }
  ctx.putImageData(im, 0, 0);
  gridImg = off; gridMeta = g;
}
function hexRgb(c) { const m = c.match(/\d+/g); return m ? m.slice(0, 3).map(Number) : [120, 120, 120]; }

/* ---------- сценарий, параметрлер ---------- */
const SCN_DESC = {
  S1: 'Датчик деректері өзгертілмейді: роботтың өз қателері ғана.',
  S2: 'Энкодер масштабы: сол +3 %, оң −2 %; гироскоп дрейфі 0.3 °/с + шу; акселерометр ығысуы 0.03 g + шу.',
  S3: 'Бастаудан кейін 6–9 с: сол дөңгелек 30 % тайғанайды; 16–19 с: сол энкодер сигналы жоғалады.' };
function showScn() { $('rScnDesc').textContent = SCN_DESC[$('rScn').value]; }
$('rScn').onchange = () => { showScn(); py({ op: 'scn', s: $('rScn').value }).then(apply); rlog('Сценарий: ' + $('rScn').selectedOptions[0].textContent); };
showScn();
let paramsShown = false;
const PMAP = { pR: ['r', 1000], pB: ['b', 1000], pT: ['ticks', 1], pV: ['base', 1], pA: ['avoid', 100], pC: ['clear', 100], pW: ['wp_tol', 100] };
function fillParams(p) {
  for (const id in PMAP) { const [k, f] = PMAP[id]; if (p[k] != null) $(id).value = +(p[k] * f).toFixed(1); }
  paramsShown = true;
}
$('rParams').addEventListener('toggle', () => { if ($('rParams').open) paramsShown = false; });
$('pApply').onclick = () => {
  const p = {};
  for (const id in PMAP) { const [k, f] = PMAP[id]; const v = parseFloat($(id).value); if (isFinite(v)) p[k] = v / f; }
  py({ op: 'params', p }).then(o => { apply(o); fillParams(o.params); });
  rlog('Параметрлер: r = ' + $('pR').value + ' мм, b = ' + $('pB').value + ' мм, импульс = ' + $('pT').value + ', жылдамдық ' + $('pV').value + ' %');
};

/* ---------- көрсеткіштер ---------- */
let errHist = [], errDirty = false, runs = [];
const f2 = (v, k = 100, d = 1) => v == null || v === '' ? '—' : (v * k).toFixed(d);
function metricsPanel() {
  const o = S; if (!o || !o.metrics) return;
  const m = o.metrics, e = m.err;
  $('mScn').textContent = '· ' + $('rScn').selectedOptions[0].textContent + (o.virtual ? ' · виртуал' : src === 'ble' ? ' · нақты робот' : '');
  $('mGen').innerHTML = `<span>Қозғалыс уақыты <b>${m.T.toFixed(1)} с</b></span>` +
    `<span>Кедергіге дейінгі мин. қашықтық <b>${m.min_front == null ? '—' : (m.min_front * 100).toFixed(0) + ' см'}</b></span>` +
    `<span>Тіреліп қалу <b>${m.bumps}</b></span><span>Сканерлеу <b>${m.scans}</b></span>` +
    `<span>A* жоспарлау <b>${m.plan_ms.toFixed(1)} мс</b></span><span>Python жүктемесі <b>${m.load.toFixed(1)} %</b></span>`;
  const K = ['odo', 'ins', 'hyb'];
  const rows = [['Маршрут ұзындығы, м', K.map(k => m.len[k].toFixed(2)), null]];
  if (e) {
    rows.push(['RMSE, см', K.map(k => e[k] ? f2(e[k].rmse) : '—'), 'min']);
    rows.push(['MAE, см', K.map(k => e[k] ? f2(e[k].mae) : '—'), 'min']);
    rows.push(['Қазіргі қате, см', K.map(k => e[k] ? f2(e[k].cur) : '—'), 'min']);
    rows.push(['Бағдар қатесі, °', K.map(k => e[k] ? (e[k].head * 57.2958).toFixed(1) : '—'), 'min']);
  }
  const last = runs[runs.length - 1];
  if (last && last.final) {
    rows.push(['Соңғы сынақ: соңғы қате, см', K.map(k => f2(last.final[k].final)), 'min']);
    rows.push(['Соңғы сынақ: дрейф, %', K.map(k => last.final[k].drift.toFixed(1)), 'min']);
    rows.push(['Соңғы сынақ: бағдар қатесі, °', K.map(k => last.final[k].head.toFixed(1)), 'min']);
  }
  $('mTab').tBodies[0].innerHTML = rows.map(([n, v, best]) => {
    let bi = -1;
    if (best) { const nums = v.map(Number); const mn = Math.min(...nums.filter(isFinite)); bi = nums.indexOf(mn); }
    return `<tr><td>${n}</td>${v.map((x, i) => `<td${i === bi ? ' class="best"' : ''}>${x}</td>`).join('')}</tr>`;
  }).join('');
  $('mErrWrap').hidden = !o.virtual && !errHist.length;
  $('mTruth').hidden = !!o.virtual || !runs.length;
  if (errDirty) drawErr();
}
function drawErr() {
  errDirty = false;
  const cv2 = $('mErr'); if (cv2.offsetParent === null) return;
  const [c, W, H] = NAV.fit(cv2);
  c.clearRect(0, 0, W, H);
  if (errHist.length < 2) { c.fillStyle = NAV.col('--mut'); c.font = '13px Segoe UI,sans-serif'; c.fillText('Маршрутты бастаңыз: қате осында сызылады', 12, H / 2); return; }
  const tmax = errHist[errHist.length - 1][0] || 1, emax = Math.max(0.05, ...errHist.map(r => Math.max(r[1], r[2], r[3]))) * 1.1;
  const L = 40, B = 20, X = t => L + (W - L - 8) * t / tmax, Y = v => H - B - (H - B - 8) * v / emax;
  c.strokeStyle = NAV.col('--line'); c.fillStyle = NAV.col('--mut'); c.font = '11px Segoe UI,sans-serif'; c.lineWidth = 1;
  for (let i = 0; i <= 4; i++) { const v = emax * i / 4; c.beginPath(); c.moveTo(L, Y(v)); c.lineTo(W - 8, Y(v)); c.stroke(); c.fillText(v.toFixed(2), 4, Y(v) + 4); }
  c.fillText('t, с: 0 … ' + tmax.toFixed(0), L, H - 5);
  [[1, '--odo'], [2, '--ins'], [3, '--hyb']].forEach(([i, col]) => {
    c.strokeStyle = NAV.col(col); c.lineWidth = 2; c.beginPath();
    errHist.forEach((r, j) => j ? c.lineTo(X(r[0]), Y(r[i])) : c.moveTo(X(r[0]), Y(r[i]))); c.stroke();
  });
}
function renderRuns() {
  const K = ['odo', 'ins', 'hyb'];
  const tri = (r, key, k2, mul = 100, d = 0) => r[key] ? K.map(k => r[key][k] ? (r[key][k][k2] * mul).toFixed(d) : '—').join(' / ') : '—';
  $('runTab').tBodies[0].innerHTML = runs.slice().reverse().map(r =>
    `<tr><td>${r.n}</td><td>${r.scn}</td><td>${r.src}</td><td>${r.T.toFixed(0)}</td>` +
    `<td class="${r.ok ? 'ok' : 'bad'}">${r.ok ? 'сәтті' : 'сәтсіз'}</td><td>${r.goal_err == null ? '—' : (r.goal_err * 100).toFixed(1)}</td>` +
    `<td>${tri(r, 'final', 'final')}</td><td>${tri(r, 'final', 'drift', 1, 1)}</td><td>${tri(r, 'err', 'rmse', 100, 1)}</td></tr>`).join('') ||
    '<tr><td colspan="9" style="text-align:left;color:var(--mut)">Әзірге сынақ жоқ. Маршрут біткенде нәтиже осында жазылады.</td></tr>';
  const S1 = runs.filter(r => r.ok).length;
  if (runs.length) rlog('Сынақтар: ' + runs.length + ', сәтті: ' + S1 + ' (' + Math.round(100 * S1 / runs.length) + ' %)');
}
renderRuns();
$('tApply').onclick = () => {
  const x = parseFloat($('tX').value), y = parseFloat($('tY').value), th = parseFloat($('tTh').value) || 0;
  if (!isFinite(x) || !isFinite(y)) { rlog('Нақты x пен y мәнін см-мен енгізіңіз', 'w'); return; }
  py({ op: 'truth_end', x: x / 100, y: y / 100, th }).then(apply);
  rlog('Нақты соңғы орын: ' + x + ', ' + y + ' см, ' + th + '°');
};
$('runCsv').onclick = async () => {
  const { csv } = await py({ op: 'runs_csv' });
  const a = document.createElement('a');
  a.href = URL.createObjectURL(new Blob(['\ufeff' + csv], { type: 'text/csv' }));
  a.download = 'synaqtar.csv'; a.click(); setTimeout(() => URL.revokeObjectURL(a.href), 2000);
};
$('runClr').onclick = () => py({ op: 'runs_clear' }).then(apply);
new ResizeObserver(() => { errDirty = true; drawErr(); }).observe($('mErr'));

/* ---------- панель ---------- */
const cm = v => { const r = Math.round(v * 100); return String(r === 0 ? 0 : r); };
const deg = a => { let d = a / D2R % 360; if (d > 180) d -= 360; if (d <= -180) d += 360; return Math.round(d) || 0; };
function panel() {
  const o = S; if (!o) return;
  const st = $('kSt'); st.textContent = o.stx;
  st.className = o.st === 'fail' ? 'bad' : o.st === 'done' ? 'ok' : '';
  $('kFr').textContent = o.front == null ? '—' : o.front >= 1.99 ? 'бос (> 2 м)' : (o.front * 100).toFixed(0) + ' см' + (o.blocked ? ' · тоқтатылды' : '');
  $('kFr').className = o.front != null && o.front < 0.25 ? 'bad' : '';
  $('kHy').textContent = cm(o.x) + ', ' + cm(o.y) + ' см';
  $('kTh').textContent = deg(o.th) + '° / ' + deg(o.the) + '°';
  $('kOd').textContent = cm(o.xo) + ', ' + cm(o.yo) + ' см';
  $('kIn').textContent = cm(o.xi) + ', ' + cm(o.yi) + ' см';
  $('kWh').textContent = cm(o.dl) + ' / ' + cm(o.dr) + ' см';
  if (o.raw) {
    $('kEnc').textContent = o.raw.eL + ' / ' + o.raw.eR;
    $('kImu').textContent = o.raw.gz.toFixed(1) + ' °/с / ' + o.raw.ax.toFixed(2) + ' g';
  }
  if (src) {
    const f = o.fl, miss = [];
    if (!(f & 1)) miss.push('MPU'); if (!(f & 2)) miss.push('VL53L0X'); if (!(f & 4)) miss.push('сол энкодер'); if (!(f & 8)) miss.push('оң энкодер');
    $('kSn').textContent = miss.length ? miss.join(', ') + ' жоқ' : 'бәрі OK';
    $('kSn').className = miss.length ? 'bad' : 'ok';
  } else { $('kSn').textContent = '—'; $('kSn').className = ''; }
  if (src === 'ble') $('rrate').textContent = o.rate ? o.rate.toFixed(0) + ' Гц' : '';
  $('rhud').innerHTML = `<b>${o.stx}</b> · t = ${o.t.toFixed(1)} с<br>${o.st === 'fail' && o.why ? '<span style="color:var(--warn)">' + o.why + '</span><br>' : ''}Нүкте: ${o.wps.length ? Math.min(o.wi + 1, o.wps.length) + ' / ' + o.wps.length : 'жоқ'} · CSV: ${o.nlog} жол`;
}

/* ---------- сурет ---------- */
function render() {
  const [c, W, H] = NAV.fit(cv);
  if (!view.s) view.s = Math.min(W / 5.0, H / 4.2);
  const s = view.s, X = x => W / 2 + (x - view.cx) * s, Y = y => H / 2 - (y - view.cy) * s;
  c.clearRect(0, 0, W, H);
  // тор сызықтары
  const x0 = view.cx - W / 2 / s, x1 = view.cx + W / 2 / s, y0 = view.cy - H / 2 / s, y1 = view.cy + H / 2 / s;
  const step = s > 140 ? 0.25 : s > 60 ? 0.5 : 1, lab = s > 260 ? 0.25 : s > 110 ? 0.5 : 1;
  c.lineWidth = 1; c.font = '11px Segoe UI,sans-serif'; c.fillStyle = NAV.col('--mut');
  for (let x = Math.ceil(x0 / step) * step; x <= x1; x += step) {
    c.strokeStyle = Math.abs(x) < 1e-6 ? NAV.col('--wall') : NAV.col('--line');
    c.beginPath(); c.moveTo(X(x), 0); c.lineTo(X(x), H); c.stroke();
    if (Math.abs(x / lab - Math.round(x / lab)) < 1e-6) c.fillText(+x.toFixed(2) + (Math.abs(x) < 1e-6 ? ' м' : ''), X(x) + 3, H - 5);
  }
  for (let y = Math.ceil(y0 / step) * step; y <= y1; y += step) {
    c.strokeStyle = Math.abs(y) < 1e-6 ? NAV.col('--wall') : NAV.col('--line');
    c.beginPath(); c.moveTo(0, Y(y)); c.lineTo(W, Y(y)); c.stroke();
    if (Math.abs(y) > 1e-6 && Math.abs(y / lab - Math.round(y / lab)) < 1e-6) c.fillText(+y.toFixed(2), 4, Y(y) - 3);
  }
  // виртуал әлем (тек виртуал роботта)
  if (world && show.tru) {
    c.fillStyle = 'rgba(122,132,154,.22)'; c.strokeStyle = 'rgba(122,132,154,.6)';
    for (const [a, b, e, f] of world.rects) { c.fillRect(X(a), Y(f), (e - a) * s, (f - b) * s); c.strokeRect(X(a), Y(f), (e - a) * s, (f - b) * s); }
    for (const [x, y, r] of world.circles) { c.beginPath(); c.arc(X(x), Y(y), r * s, 0, 7); c.fill(); c.stroke(); }
  }
  // торлы карта
  if (gridImg && show.map) {
    const g = gridMeta;
    c.imageSmoothingEnabled = false;
    c.drawImage(gridImg, X(g.org), Y(g.org + g.ny * g.res), g.nx * g.res * s, g.ny * g.res * s);
  }
  if (show.pts) { c.fillStyle = NAV.col('--warn'); for (const [x, y] of pts) c.fillRect(X(x) - 1.5, Y(y) - 1.5, 3, 3); }
  // траекториялар
  const line = (a, colr, w, dash) => {
    if (a.length < 2) return;
    c.strokeStyle = colr; c.lineWidth = w; c.setLineDash(dash || []); c.beginPath();
    a.forEach((p, i) => i ? c.lineTo(X(p[0]), Y(p[1])) : c.moveTo(X(p[0]), Y(p[1]))); c.stroke(); c.setLineDash([]);
  };
  if (show.tru) line(trail.tru, NAV.col('--tru'), 1.6, [5, 4]);
  if (show.odo) line(trail.odo, NAV.col('--odo'), 2);
  if (show.ins) line(trail.ins, NAV.col('--ins'), 2);
  if (show.hyb) line(trail.hyb, NAV.col('--hyb'), 2.6);
  const o = S;
  if (!o) { requestAnimationFrame(loop); return; }
  // маршрут
  if (o.wps.length) {
    c.strokeStyle = NAV.col('--warn'); c.lineWidth = 1.5; c.setLineDash([6, 5]); c.beginPath();
    c.moveTo(X(0), Y(0)); o.wps.forEach(p => c.lineTo(X(p[0]), Y(p[1]))); c.stroke(); c.setLineDash([]);
    o.wps.forEach((p, i) => {
      c.fillStyle = i < o.wi ? NAV.col('--wall') : NAV.col('--warn');
      c.beginPath(); c.arc(X(p[0]), Y(p[1]), 10, 0, 7); c.fill();
      c.fillStyle = '#fff'; c.font = 'bold 11px Segoe UI,sans-serif'; c.textAlign = 'center'; c.fillText(i + 1, X(p[0]), Y(p[1]) + 4); c.textAlign = 'left';
    });
  }
  // VL53L0X: соңғы скан сәулелері және конус
  const so = (o.params && o.params.s_off) || 0.05;
  const th = o.th, sx = o.x + so * Math.cos(th), sy = o.y + so * Math.sin(th);
  o.dist.forEach((d, i) => {
    if (d == null) return;
    const a = th + (30 + i * 10 - 90) * D2R, r = Math.min(d, 1.5);
    c.strokeStyle = d < 0.3 ? 'rgba(255,107,87,.55)' : d < 0.6 ? 'rgba(255,138,61,.4)' : 'rgba(47,207,143,.25)';
    c.lineWidth = 1; c.beginPath(); c.moveTo(X(sx), Y(sy)); c.lineTo(X(sx + r * Math.cos(a)), Y(sy + r * Math.sin(a))); c.stroke();
  });
  const sa = th + (o.servo - 90) * D2R, cr = (o.front != null && o.servo === 90 ? Math.min(o.front, 1.5) : 0.6);
  c.fillStyle = 'rgba(255,211,77,.28)'; c.beginPath(); c.moveTo(X(sx), Y(sy));
  c.arc(X(sx), Y(sy), cr * s, -(sa + 12.5 * D2R), -(sa - 12.5 * D2R)); c.closePath(); c.fill();
  // нақты орын (виртуал) — контур
  if (o.truth && show.tru) {
    c.save(); c.translate(X(o.truth.x), Y(o.truth.y)); c.rotate(-o.truth.th);
    c.strokeStyle = NAV.col('--tru'); c.setLineDash([3, 3]); c.lineWidth = 1.2; c.strokeRect(-0.05 * s, -0.08 * s, 0.24 * s, 0.16 * s); c.restore(); c.setLineDash([]);
  }
  // робот (гибрид бағасы бойынша)
  c.save(); c.translate(X(o.x), Y(o.y)); c.rotate(-th); c.scale(1, -1);
  c.translate((so - 0.15) * s, 0);                     // сызбадағы сенсор 0.15 м-де, нақты роботта s_off
  NAV.drawRobot(c, s, o.dl / 0.033, o.dr / 0.033, [[0.15, 0, (o.servo - 90) * D2R]]); c.restore();
  requestAnimationFrame(loop);
}
let lastR = 0;
function loop(ts) {
  if (dirty || ts - lastR > 500) { if (ts - lastR > 30) { dirty = false; lastR = ts; render(); return; } }
  requestAnimationFrame(loop);
}
requestAnimationFrame(loop);
new ResizeObserver(() => { dirty = true; }).observe($('rwrap'));

/* ---------- карта: нүкте қою, жылжыту, үлкейту ---------- */
let drag = null;
cv.addEventListener('pointerdown', e => { drag = { x: e.clientX, y: e.clientY, cx: view.cx, cy: view.cy, moved: false }; cv.setPointerCapture(e.pointerId); });
cv.addEventListener('pointermove', e => {
  if (!drag) return;
  const dx = e.clientX - drag.x, dy = e.clientY - drag.y;
  if (Math.hypot(dx, dy) > 6) drag.moved = true;
  if (drag.moved) { view.cx = drag.cx - dx / view.s; view.cy = drag.cy + dy / view.s; dirty = true; }
});
cv.addEventListener('pointerup', e => {
  if (drag && !drag.moved) {
    const r = cv.getBoundingClientRect();
    const x = view.cx + (e.clientX - r.left - r.width / 2) / view.s, y = view.cy - (e.clientY - r.top - r.height / 2) / view.s;
    py({ op: 'wp', x: +x.toFixed(2), y: +y.toFixed(2) }).then(apply);
  }
  drag = null;
});
cv.addEventListener('wheel', e => {
  e.preventDefault();
  const k = Math.exp(-e.deltaY * 0.0015);
  view.s = Math.max(30, Math.min(600, view.s * k)); dirty = true;
}, { passive: false });

/* ---------- батырмалар ---------- */
$('rBle').onclick = connectBle;
$('rMock').onclick = startMock;
$('rDisc').onclick = disconnect;
$('rSq').onclick = () => py({ op: 'square', s: Math.min(3, Math.max(0.3, +$('rSide').value || 1)) }).then(apply);
$('rClr').onclick = () => py({ op: 'wpclr' }).then(apply);
$('rGo').onclick = () => { errHist = []; errDirty = true; py({ op: 'scn', s: $('rScn').value }).then(() => py({ op: 'go' })).then(apply); };
$('rHalt').onclick = () => py({ op: 'halt' }).then(apply);
$('rReset').onclick = async () => {
  if (src === 'mock') { await startMock(); return; }
  apply(await py({ op: 'reset' })); clearTrails();
};
$('rCsv').onclick = async () => {
  const { csv } = await py({ op: 'csv' });
  const a = document.createElement('a');
  a.href = URL.createObjectURL(new Blob([csv], { type: 'text/csv' }));
  a.download = 'robot_log.csv'; a.click(); setTimeout(() => URL.revokeObjectURL(a.href), 2000);
};
$('rLogCopy').onclick = () => {
  const t = logLines.join('\n') || 'журнал бос';
  (navigator.clipboard ? navigator.clipboard.writeText(t) : Promise.reject()).then(() => rlog('Журнал көшірілді', 'g')).catch(() => rlog('Көшіру мүмкін болмады'));
};
$('rRadar').onchange = () => py({ op: 'radar', on: $('rRadar').checked }).then(apply);
$('rSpeed').oninput = () => { speed = +$('rSpeed').value; $('rSpv').textContent = speed; };
document.querySelectorAll('#rlegend input').forEach(i => i.onchange = () => { show[i.dataset.r] = i.checked; dirty = true; });

/* ---------- қолмен басқару ---------- */
let lastMan = '';
function sendManual(l, r) {
  const k = l + ',' + r; if (k === lastMan) return; lastMan = k;
  py({ op: 'manual', l, r }).then(apply);
}
document.querySelectorAll('#rpad button').forEach(b => {
  b.addEventListener('pointerdown', e => {
    e.preventDefault(); b.setPointerCapture(e.pointerId); b.classList.add('on');
    padDir = [+b.dataset.l, +b.dataset.r];
    const turn = padDir[0] !== padDir[1] ? 0.75 : 1;
    sendManual(Math.round(padDir[0] * speed * turn), Math.round(padDir[1] * speed * turn));
  });
  ['pointerup', 'pointercancel', 'lostpointercapture'].forEach(ev => b.addEventListener(ev, () => {
    b.classList.remove('on'); if (padDir) { padDir = null; sendManual(0, 0); }
  }));
});
const KEYMAP = { KeyW: 'f', ArrowUp: 'f', KeyS: 'b', ArrowDown: 'b', KeyA: 'l', ArrowLeft: 'l', KeyD: 'r', ArrowRight: 'r' };
function keyDrive() {
  const f = keys.has('f'), b = keys.has('b'), l = keys.has('l'), r = keys.has('r');
  let v = f ? 1 : b ? -1 : 0, w = l ? 1 : r ? -1 : 0, L, R;
  if (!v) { L = -w * 0.75; R = w * 0.75; } else { L = v * (w > 0 ? 0.45 : 1); R = v * (w < 0 ? 0.45 : 1); }
  sendManual(Math.round(L * speed), Math.round(R * speed));
}
addEventListener('keydown', e => {
  const k = KEYMAP[e.code];
  if (!k || !src || /INPUT|SELECT|TEXTAREA/.test(document.activeElement.tagName)) return;
  e.preventDefault();
  if (!keys.has(k)) { keys.add(k); keyDrive(); }
});
addEventListener('keyup', e => { const k = KEYMAP[e.code]; if (k && keys.delete(k)) keyDrive(); });
addEventListener('blur', () => { if (keys.size) { keys.clear(); keyDrive(); } });

setConn('Қосылмаған', '');
rlog('Дайын. Bluetooth арқылы қосылыңыз немесе виртуал роботты іске қосыңыз.');
})();
