// Sistem Chooper — Web Console
// Polling /api/status every 500ms, render live values + canvas chart.

const POLL_MS    = 500;
const CHART_LEN  = 120;          // 120 sampel × 500ms = 60 detik window

const $ = id => document.getElementById(id);

// ---- Ring buffer untuk chart ----
const buf = { rpm: [], sp: [] };
for (let i = 0; i < CHART_LEN; i++) { buf.rpm.push(null); buf.sp.push(null); }

function pushSample(rpm, sp) {
  buf.rpm.push(rpm); buf.rpm.shift();
  buf.sp.push(sp);   buf.sp.shift();
}

// ---- Chart renderer (HiDPI-aware) ----
const canvas = $('chart');
const ctx    = canvas.getContext('2d');

function resizeCanvas() {
  const dpr = window.devicePixelRatio || 1;
  const rect = canvas.getBoundingClientRect();
  canvas.width  = Math.round(rect.width  * dpr);
  canvas.height = Math.round(rect.height * dpr);
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
}
window.addEventListener('resize', () => { resizeCanvas(); drawChart(); });

function drawChart() {
  const rect = canvas.getBoundingClientRect();
  const w = rect.width, h = rect.height;
  ctx.clearRect(0, 0, w, h);

  // y range: 0 .. maxObserved (round up to 100), min 200 supaya tidak gepeng
  let maxY = 200;
  for (const v of buf.rpm) if (v != null && v > maxY) maxY = v;
  for (const v of buf.sp)  if (v != null && v > maxY) maxY = v;
  maxY = Math.ceil(maxY / 100) * 100 + 100;

  const padL = 36, padR = 8, padT = 8, padB = 20;
  const cw = w - padL - padR, ch = h - padT - padB;

  // Grid + Y labels
  ctx.strokeStyle = '#1f2933'; ctx.lineWidth = 1;
  ctx.fillStyle   = '#5a6573'; ctx.font = '11px sans-serif';
  ctx.textAlign = 'right'; ctx.textBaseline = 'middle';
  const steps = 4;
  for (let i = 0; i <= steps; i++) {
    const y = padT + ch * (1 - i / steps);
    ctx.beginPath(); ctx.moveTo(padL, y); ctx.lineTo(padL + cw, y); ctx.stroke();
    ctx.fillText(Math.round(maxY * i / steps), padL - 4, y);
  }
  // X axis (time)
  ctx.textAlign = 'center'; ctx.textBaseline = 'top';
  for (let s = 0; s <= 60; s += 15) {
    const x = padL + cw * (1 - s / 60);
    ctx.fillText(`-${s}s`, x, padT + ch + 4);
  }

  // Plot series
  const plot = (arr, color, width) => {
    ctx.strokeStyle = color; ctx.lineWidth = width;
    ctx.beginPath(); let started = false;
    for (let i = 0; i < arr.length; i++) {
      const v = arr[i]; if (v == null) { started = false; continue; }
      const x = padL + cw * (i / (CHART_LEN - 1));
      const y = padT + ch * (1 - v / maxY);
      if (!started) { ctx.moveTo(x, y); started = true; } else ctx.lineTo(x, y);
    }
    ctx.stroke();
  };
  plot(buf.sp,  '#fbbf24', 1.5);
  plot(buf.rpm, '#4cc9f0', 2);
}

// ---- Status polling ----
let lastErr = false;

async function poll() {
  try {
    const r = await fetch('/api/status', { cache: 'no-store' });
    if (!r.ok) throw new Error('http ' + r.status);
    const s = await r.json();
    applyStatus(s);
    if (lastErr) { lastErr = false; $('net').textContent = 'online'; }
  } catch (e) {
    lastErr = true;
    $('net').textContent = 'offline — ' + e.message;
  }
}

function applyStatus(s) {
  // big metrics
  $('m-rpm').textContent = s.current_rpm;
  $('m-sp').textContent  = s.setpoint_rpm;
  $('m-pwm').textContent = s.current_pwm;

  // badges
  const bs = $('badge-state');
  bs.className = 'badge state-' + s.state.toLowerCase();
  bs.textContent = s.state;
  const bm = $('badge-mode');
  bm.className = 'badge mode-' + s.mode.toLowerCase();
  bm.textContent = s.mode;
  const be = $('badge-estop');
  be.className = 'badge ' + (s.estop ? 'estop-on' : 'estop-off');
  be.textContent = s.estop ? 'ESTOP AKTIF' : 'ESTOP OK';

  // form fields — populate only if user not editing
  setIfNotFocused('in-sp',    s.setpoint_rpm);
  setIfNotFocused('in-pwm',   s.manual_pwm);
  setIfNotFocused('in-kp',    s.kp.toFixed(3));
  setIfNotFocused('in-ki',    s.ki.toFixed(3));
  setIfNotFocused('in-kd',    s.kd.toFixed(3));
  setIfNotFocused('in-calib', s.calib.toFixed(3));
  if (document.activeElement !== $('in-mode'))
    $('in-mode').value = s.mode === 'MANUAL' ? 'manual' : 'auto';

  // chart
  pushSample(s.current_rpm, s.setpoint_rpm);
  drawChart();

  // network indicator with uptime
  if (!lastErr) $('net').textContent = `online · uptime ${formatMs(s.uptime_ms)}`;
}

function setIfNotFocused(id, val) {
  const el = $(id);
  if (document.activeElement !== el) el.value = val;
}

function formatMs(ms) {
  const s = Math.floor(ms / 1000);
  const h = Math.floor(s / 3600), m = Math.floor((s % 3600) / 60), ss = s % 60;
  return (h ? h + 'h ' : '') + (m < 10 ? '0' + m : m) + ':' + (ss < 10 ? '0' + ss : ss);
}

// ---- API helpers ----
async function apiCall(path) {
  try {
    const r = await fetch(path, { cache: 'no-store' });
    return await r.json();
  } catch (e) {
    alert('Gagal: ' + e.message);
    return null;
  }
}

// ---- Button handlers ----
$('btn-start').onclick   = () => apiCall('/api/start');
$('btn-stop').onclick    = () => apiCall('/api/stop');
$('btn-resume').onclick  = () => apiCall('/api/resume');
$('btn-restart').onclick = () => {
  if (confirm('Restart ESP32?')) fetch('/api/restart', { method: 'POST' });
};

$('btn-set-sp').onclick    = () => apiCall(`/api/setpoint?value=${$('in-sp').value}`);
$('btn-set-pwm').onclick   = () => apiCall(`/api/manpwm?value=${$('in-pwm').value}`);
$('btn-set-mode').onclick  = () => apiCall(`/api/mode?value=${$('in-mode').value}`);
$('btn-set-pid').onclick   = () => apiCall(`/api/pid?kp=${$('in-kp').value}&ki=${$('in-ki').value}&kd=${$('in-kd').value}`);
$('btn-set-calib').onclick = () => apiCall(`/api/calib?value=${$('in-calib').value}`);

// ---- Boot ----
resizeCanvas();
drawChart();
poll();
setInterval(poll, POLL_MS);
