'use strict';

// ---------------- 数据缓冲 ----------------
const MAX_POINTS = 3000;          // 最多保留 30 s（100 Hz）
let data = [];                    // 采样点数组，来自 SSE
let paused = false;
let pidLoaded = false;
let lastStatus = null;

const $ = (id) => document.getElementById(id);

// ---------------- HTTP 工具 ----------------
async function post(path, body) {
  try {
    const res = await fetch(path, {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: body ? JSON.stringify(body) : '{}',
    });
    const j = await res.json();
    if (!j.ok) console.warn(path, j.error);
    return j;
  } catch (e) {
    console.warn(path, e);
    return null;
  }
}

// ---------------- SSE 实时数据 ----------------
function connect() {
  const es = new EventSource('/api/stream');
  es.onmessage = (ev) => {
    const msg = JSON.parse(ev.data);
    lastStatus = msg;
    updateStatus(msg);
    if (!paused && msg.samples.length) {
      // 断线重连后服务器会补发历史，按 seq 去重
      const lastSeq = data.length ? data[data.length - 1].seq : 0;
      for (const s of msg.samples) if (s.seq > lastSeq) data.push(s);
      if (data.length > MAX_POINTS) data = data.slice(data.length - MAX_POINTS);
    }
  };
  es.onerror = () => {
    $('online-dot').className = 'dot';
    $('online-text').textContent = '与服务器断开，重连中…';
  };
}

function fmt(v, d = 1) { return (v === undefined || v === null) ? '-' : Number(v).toFixed(d); }

function updateStatus(st) {
  $('iface').textContent = st.iface;
  $('online-dot').className = 'dot ' + (st.online ? 'on' : 'off');
  $('online-text').textContent = st.online ? '电机在线' : '电机离线';
  $('rx-fps').textContent = st.rx_fps;
  $('tx-fps').textContent = st.tx_fps;
  $('mode-text').textContent = { stop: '停机', current: '开环电流', speed: '速度闭环' }[st.mode];
  $('event').textContent = st.event || '';
  $('max-rpm').textContent = st.limits.max_rpm;
  $('max-cur').textContent = st.limits.max_current;

  // 服务端模式为准（例如心跳超时被自动停机后，单选框要跟着变）
  const radio = document.querySelector(`input[name=mode][value=${st.mode}]`);
  if (radio && !radio.checked) radio.checked = true;

  if (!pidLoaded) {
    for (const k of ['kp', 'ki', 'kd', 'max_out', 'max_iout']) $(k).value = st.pid[k];
    $('rpm').value = $('rpm-slider').value = st.target_rpm;
    $('current').value = $('current-slider').value = st.target_current;
    for (const id of ['rpm-slider', 'current-slider']) {
      const lim = id === 'rpm-slider' ? st.limits.max_rpm : st.limits.max_current;
      $(id).min = -lim; $(id).max = lim;
    }
    pidLoaded = true;
  }

  const s = st.samples.length ? st.samples[st.samples.length - 1] : null;
  if (s) {
    $('v-rpm').textContent = fmt(s.rpm, 0);
    $('v-cur').textContent = s.cur_fdb;
    $('v-cmd').textContent = fmt(s.cur_cmd);
    $('v-temp').textContent = s.temp;
    $('v-ecd').textContent = s.ecd;
    $('v-pout').textContent = fmt(s.pout);
    $('v-iout').textContent = fmt(s.iout);
    $('v-dout').textContent = fmt(s.dout);
  }
}

// ---------------- 控件 ----------------
document.querySelectorAll('input[name=mode]').forEach((r) =>
  r.addEventListener('change', () => post('/api/mode', { mode: r.value })));

function bindTarget(numId, sliderId, key) {
  const num = $(numId), slider = $(sliderId);
  const send = (v) => post('/api/target', { [key]: Number(v) });
  slider.addEventListener('input', () => { num.value = slider.value; send(slider.value); });
  num.addEventListener('change', () => { slider.value = num.value; send(num.value); });
}
bindTarget('rpm', 'rpm-slider', 'rpm');
bindTarget('current', 'current-slider', 'current');

$('apply-pid').addEventListener('click', async () => {
  const body = {};
  for (const k of ['kp', 'ki', 'kd', 'max_out', 'max_iout']) body[k] = Number($(k).value);
  const j = await post('/api/pid', body);
  if (j && j.ok) for (const k in j.pid) $(k).value = j.pid[k];   // 回显服务端限幅后的值
});

const estop = () => post('/api/estop');
$('estop').addEventListener('click', estop);
document.addEventListener('keydown', (e) => {
  if (e.code === 'Space' && !['INPUT', 'SELECT'].includes(e.target.tagName)) {
    e.preventDefault();
    estop();
  }
});

$('pause').addEventListener('click', () => {
  paused = !paused;
  $('pause').textContent = paused ? '继续' : '暂停';
});
$('clear').addEventListener('click', () => { data = []; });

$('export').addEventListener('click', () => {
  const win = visibleData();
  const cols = ['t', 'mode', 'online', 'set', 'rpm', 'cur_cmd', 'cur_fdb', 'temp', 'ecd', 'pout', 'iout', 'dout'];
  const csv = [cols.join(',')].concat(win.map((s) => cols.map((c) => s[c]).join(','))).join('\n');
  const a = document.createElement('a');
  a.href = URL.createObjectURL(new Blob([csv], { type: 'text/csv' }));
  a.download = `m3508_${new Date().toISOString().replace(/[:.]/g, '-')}.csv`;
  a.click();
  URL.revokeObjectURL(a.href);
});

// 网页心跳：非停机模式下服务端超过 1 s 收不到就自动停机
setInterval(() => post('/api/heartbeat'), 200);

// ---------------- Canvas 曲线 ----------------
function visibleData() {
  if (!data.length) return [];
  const span = Number($('window').value) * 1000;
  const tEnd = data[data.length - 1].t;
  let i = data.length - 1;
  while (i > 0 && data[i - 1].t >= tEnd - span) i--;
  return data.slice(i);
}

function niceRange(min, max) {
  if (min === max) { min -= 1; max += 1; }
  const pad = (max - min) * 0.1;
  min -= pad; max += pad;
  const step = Math.pow(10, Math.floor(Math.log10((max - min) / 4)));
  const nice = [1, 2, 5, 10].map((m) => m * step).find((s) => (max - min) / s <= 6);
  return { min: Math.floor(min / nice) * nice, max: Math.ceil(max / nice) * nice, step: nice };
}

function drawChart(canvas, pts, series) {
  const dpr = window.devicePixelRatio || 1;
  const w = canvas.clientWidth, h = canvas.clientHeight;
  if (canvas.width !== w * dpr || canvas.height !== h * dpr) {
    canvas.width = w * dpr; canvas.height = h * dpr;
  }
  const ctx = canvas.getContext('2d');
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.clearRect(0, 0, w, h);

  const L = 56, R = 10, T = 8, B = 22;
  const pw = w - L - R, ph = h - T - B;
  if (pw <= 0 || ph <= 0) return;

  const span = Number($('window').value) * 1000;
  const tEnd = pts.length ? pts[pts.length - 1].t : 0;
  const tStart = tEnd - span;

  let lo = Infinity, hi = -Infinity;
  for (const p of pts) for (const s of series) { const v = p[s.key]; if (v < lo) lo = v; if (v > hi) hi = v; }
  if (!isFinite(lo)) { lo = -1; hi = 1; }
  const r = niceRange(lo, hi);
  const X = (t) => L + ((t - tStart) / span) * pw;
  const Y = (v) => T + (1 - (v - r.min) / (r.max - r.min)) * ph;

  // 网格与刻度
  ctx.font = '11px ui-monospace, monospace';
  ctx.fillStyle = '#7d8896';
  ctx.strokeStyle = '#2a303a';
  ctx.lineWidth = 1;
  ctx.textAlign = 'right'; ctx.textBaseline = 'middle';
  for (let v = r.min; v <= r.max + 1e-9; v += r.step) {
    const y = Math.round(Y(v)) + 0.5;
    ctx.beginPath(); ctx.moveTo(L, y); ctx.lineTo(L + pw, y); ctx.stroke();
    ctx.fillText(Number(v.toFixed(6)).toString(), L - 6, y);
  }
  ctx.textAlign = 'center'; ctx.textBaseline = 'top';
  const tStep = span <= 5000 ? 1000 : span <= 10000 ? 2000 : 5000;
  for (let t = Math.ceil(tStart / tStep) * tStep; t <= tEnd; t += tStep) {
    const x = Math.round(X(t)) + 0.5;
    ctx.beginPath(); ctx.moveTo(x, T); ctx.lineTo(x, T + ph); ctx.stroke();
    ctx.fillText(((t - tEnd) / 1000).toFixed(0) + 's', x, T + ph + 4);
  }
  if (r.min < 0 && r.max > 0) {   // 0 轴加粗
    ctx.strokeStyle = '#4a5260';
    const y = Math.round(Y(0)) + 0.5;
    ctx.beginPath(); ctx.moveTo(L, y); ctx.lineTo(L + pw, y); ctx.stroke();
  }

  // 曲线
  ctx.save();
  ctx.beginPath(); ctx.rect(L, T, pw, ph); ctx.clip();
  for (const s of series) {
    ctx.strokeStyle = s.color;
    ctx.lineWidth = s.width || 1.5;
    ctx.beginPath();
    pts.forEach((p, i) => (i ? ctx.lineTo(X(p.t), Y(p[s.key])) : ctx.moveTo(X(p.t), Y(p[s.key]))));
    ctx.stroke();
  }
  ctx.restore();
}

const SPEED_SERIES = [
  { key: 'set', color: '#ffb224', width: 1.2 },
  { key: 'rpm', color: '#3dd68c', width: 1.8 },
];
const CURRENT_SERIES = [
  { key: 'pout', color: '#9b8afb', width: 1 },
  { key: 'iout', color: '#46c8c8', width: 1 },
  { key: 'dout', color: '#a0a0a0', width: 1 },
  { key: 'cur_fdb', color: '#ff6b81', width: 1.5 },
  { key: 'cur_cmd', color: '#52a9ff', width: 1.8 },
];

function render() {
  const pts = visibleData();
  // 速度图只画速度模式下的目标值，其他模式目标值是电流，不宜画在 rpm 轴上
  const speedPts = pts.map((p) => (p.mode === 'speed' ? p : { ...p, set: p.rpm }));
  drawChart($('chart-speed'), speedPts, SPEED_SERIES);
  drawChart($('chart-current'), pts, CURRENT_SERIES);
  requestAnimationFrame(render);
}

connect();
requestAnimationFrame(render);
