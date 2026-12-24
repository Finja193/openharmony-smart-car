#include "http.hpp"

namespace rk {

// 自包含 HTML + Canvas 页面，无外部依赖（设备无外网也能用）。
// 功能：IDW 平滑插值 + 连续色场 + 等值线 + 属性过滤 + 预测曲线。
const char* webIndexHtml()
{
    static const char* html = R"HTML(<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>RK3568 环境三维感知</title>
<style>
  :root { color-scheme: dark; }
  body { margin:0; background:#0e1116; color:#e6edf3; font:14px/1.5 -apple-system,Segoe UI,Roboto,sans-serif; }
  header { padding:12px 18px; border-bottom:1px solid #222a35; display:flex; gap:18px; align-items:baseline; flex-wrap:wrap; }
  h1 { font-size:16px; margin:0; font-weight:600; }
  .muted { color:#8b949e; font-size:12px; }
  main { display:grid; grid-template-columns: minmax(320px,1.15fr) minmax(320px,1fr); gap:16px; padding:16px; }
  .card { background:#161b22; border:1px solid #222a35; border-radius:8px; padding:12px; }
  .card h2 { font-size:13px; margin:0 0 8px; color:#9db4d0; font-weight:600; }
  canvas { width:100%; display:block; }
  #grid { cursor:grab; touch-action:none; }
  #grid:active { cursor:grabbing; }
  .controls { display:flex; gap:14px; flex-wrap:wrap; align-items:center; margin-top:8px; font-size:12px; color:#9db4d0; }
  .controls label { display:flex; gap:6px; align-items:center; }
  .controls input[type=range] { width:110px; }
  #stats { padding:0 16px 16px; display:flex; gap:22px; flex-wrap:wrap; }
  .kv { display:flex; gap:6px; align-items:baseline; }
  .kv b { font-size:18px; }
  .up { color:#ff6b5e; } .down { color:#4da3ff; } .flat { color:#8b949e; }
  @media (max-width: 760px) { main { grid-template-columns: 1fr; } }
</style>
</head>
<body>
<header>
  <h1>RK3568 · 三维环境感知</h1>
  <span class="muted" id="conn">连接中…</span>
  <span class="muted">拖动旋转 · 滚轮缩放</span>
</header>
<main>
  <div class="card">
    <h2 id="gridTitle">温度场（IDW 插值 + 等值线）</h2>
    <canvas id="grid" width="820" height="560"></canvas>
    <div class="controls">
      <label>视图 <select id="viewSel"><option value="2d">平面场</option><option value="3d">3D 切片</option></select></label>
      <label>物理量 <select id="fieldSel">
        <option value="airT">空气温度</option>
        <option value="airH">相对湿度</option>
        <option value="surfT">地表温度</option>
        <option value="lux">照度</option>
        <option value="deltaT">地表-气温差</option>
      </select></label>
      <label>下限 <input id="lo" type="range" min="0" max="100" value="0"><span id="loV">-</span></label>
      <label>上限 <input id="hi" type="range" min="0" max="100" value="100"><span id="hiV">-</span></label>
      <label>等值线 <input id="nc" type="range" min="0" max="12" value="6"><span id="ncV">6</span></label>
    </div>
  </div>
  <div class="card">
    <h2 id="chartTitle">温度趋势与 5 分钟预测</h2>
    <canvas id="chart" width="760" height="300"></canvas>
    <div class="muted" style="margin-top:8px" id="predText"></div>
  </div>
</main>
<div id="stats"></div>

<script>
const gridCanvas = document.getElementById('grid');
const chartCanvas = document.getElementById('chart');
const statsEl = document.getElementById('stats');
const connEl = document.getElementById('conn');
const predEl = document.getElementById('predText');
const loEl = document.getElementById('lo');
const hiEl = document.getElementById('hi');
const loVEl = document.getElementById('loV');
const hiVEl = document.getElementById('hiV');
const ncEl = document.getElementById('nc');
const ncVEl = document.getElementById('ncV');
const fieldSel = document.getElementById('fieldSel');
const gridTitle = document.getElementById('gridTitle');
const chartTitle = document.getElementById('chartTitle');
let curField = 'airT';
let curView = '2d';
const viewSel = document.getElementById('viewSel');

let state = null;
let field = null;            // { N, vals, min, max }
let yaw = Math.PI / 5;
let zoom = 1.0;
let dragging = false;
let lastX = 0;

// 与后端 heatColor 一致的配色
function heat(v, min, max) {
  let n = (v - min) / ((max - min) || 1);
  if (n < 0) n = 0; if (n > 1) n = 1;
  const stops = [
    [0.00, 0, 0, 255], [0.25, 0, 255, 255], [0.50, 0, 255, 0],
    [0.75, 255, 255, 0], [1.00, 255, 0, 0]
  ];
  for (let i = 1; i < stops.length; i++) {
    if (n <= stops[i][0]) {
      const a = stops[i-1], b = stops[i];
      const t = (n - a[0]) / (b[0] - a[0]);
      return [a[1] + (b[1]-a[1])*t, a[2] + (b[2]-a[2])*t, a[3] + (b[3]-a[3])*t];
    }
  }
  return [255, 0, 0];
}
function css(c, k) {
  const r = Math.max(0, Math.min(255, c[0] * (k||1)));
  const g = Math.max(0, Math.min(255, c[1] * (k||1)));
  const b = Math.max(0, Math.min(255, c[2] * (k||1)));
  return `rgb(${Math.round(r)},${Math.round(g)},${Math.round(b)})`;
}

// IDW 反距离加权插值：把稀疏采样点插成 N×N 连续场
function buildField(st) {
  const N = 40;
  const pts = [];
  for (let r = 0; r < st.rows; r++) {
    for (let c = 0; c < st.cols; c++) {
      const cell = st.cells[r * st.cols + c];
      if (cell && cell.has) pts.push({ x: c, y: r, v: cell.v });
    }
  }
  if (pts.length === 0) return null;
  let min = pts[0].v, max = pts[0].v;
  for (const p of pts) { if (p.v < min) min = p.v; if (p.v > max) max = p.v; }

  const vals = new Float32Array(N * N);
  for (let j = 0; j < N; j++) {
    for (let i = 0; i < N; i++) {
      const x = (st.cols - 1) * i / (N - 1);
      const y = (st.rows - 1) * j / (N - 1);
      let num = 0, den = 0, exact = false;
      for (const p of pts) {
        const d2 = (p.x - x) * (p.x - x) + (p.y - y) * (p.y - y);
        if (d2 < 1e-6) { num = p.v; den = 1; exact = true; break; }
        const w = 1.0 / (d2 * d2);       // 幂次 4，平滑度较高
        num += w * p.v; den += w;
      }
      vals[j * N + i] = exact ? num : num / den;
    }
  }
  return { N, vals, min, max };
}

function currentRange() {
  if (!field) return [0, 1];
  const span = field.max - field.min || 1;
  const lo = field.min + span * (loEl.value / 100);
  const hi = field.min + span * (hiEl.value / 100);
  return [lo, hi];
}

function drawField() {
  const ctx = gridCanvas.getContext('2d');
  const W = gridCanvas.width, H = gridCanvas.height;
  ctx.clearRect(0, 0, W, H);

  if (!state || !field) {
    ctx.fillStyle = '#3a4553'; ctx.font = '14px sans-serif';
    ctx.fillText('等待数据…', W / 2 - 40, H / 2);
    return;
  }

  const rows = state.rows, cols = state.cols;
  const N = field.N;
  const cos = Math.cos(yaw), sin = Math.sin(yaw);

  const cx = W / 2, cy = H * 0.60;
  const unit = Math.max(W / (cols + rows) * 1.35, 40) * zoom;
  const isoW = unit;
  const isoH = unit * 0.55;
  const heightScale = H * 0.32 * zoom / (field.max - field.min || 1);
  const baseH = -field.min * heightScale;

  const [lo, hi] = currentRange();
  const loV = Math.min(lo, hi), hiV = Math.max(lo, hi);

  function proj(gx, gz, v) {
    const x = gx - (cols - 1) / 2;
    const z = gz - (rows - 1) / 2;
    const rx = x * cos - z * sin;
    const rz = x * sin + z * cos;
    return {
      X: cx + rx * isoW,
      Y: cy + rz * isoH - (v * heightScale + baseH),
      depth: rz
    };
  }

  // 收集密集格子的四边形，按深度排序后绘制
  const quads = [];
  for (let j = 0; j < N - 1; j++) {
    for (let i = 0; i < N - 1; i++) {
      const v00 = field.vals[j * N + i];
      const v10 = field.vals[j * N + i + 1];
      const v11 = field.vals[(j + 1) * N + i + 1];
      const v01 = field.vals[(j + 1) * N + i];
      const avg = (v00 + v10 + v11 + v01) / 4;
      const gx0 = (cols - 1) * i / (N - 1);
      const gx1 = (cols - 1) * (i + 1) / (N - 1);
      const gz0 = (rows - 1) * j / (N - 1);
      const gz1 = (rows - 1) * (j + 1) / (N - 1);
      const p00 = proj(gx0, gz0, v00), p10 = proj(gx1, gz0, v10);
      const p11 = proj(gx1, gz1, v11), p01 = proj(gx0, gz1, v01);
      quads.push({
        avg, p00, p10, p11, p01,
        depth: (p00.depth + p10.depth + p11.depth + p01.depth) / 4
      });
    }
  }
  quads.sort((a, b) => a.depth - b.depth);

  for (const q of quads) {
    const inRange = q.avg >= loV && q.avg <= hiV;
    const c = heat(q.avg, field.min, field.max);
    ctx.beginPath();
    ctx.moveTo(q.p00.X, q.p00.Y);
    ctx.lineTo(q.p10.X, q.p10.Y);
    ctx.lineTo(q.p11.X, q.p11.Y);
    ctx.lineTo(q.p01.X, q.p01.Y);
    ctx.closePath();
    ctx.fillStyle = inRange ? css(c) : 'rgba(60,70,85,0.25)';
    ctx.fill();
    if (inRange) {
      // 细描边消除相邻面之间的缝
      ctx.strokeStyle = css(c);
      ctx.lineWidth = 0.6;
      ctx.stroke();
    }
  }

  // 等值线（Marching Squares）
  const nLines = parseInt(ncEl.value, 10);
  if (nLines > 0) {
    ctx.strokeStyle = 'rgba(255,255,255,0.55)';
    ctx.lineWidth = 1;
    for (let k = 1; k <= nLines; k++) {
      const level = field.min + (field.max - field.min) * k / (nLines + 1);
      for (let j = 0; j < N - 1; j++) {
        for (let i = 0; i < N - 1; i++) {
          const a = field.vals[j * N + i], b = field.vals[j * N + i + 1];
          const c2 = field.vals[(j + 1) * N + i + 1], d = field.vals[(j + 1) * N + i];
          const idx = (a > level ? 1 : 0) | (b > level ? 2 : 0) | (c2 > level ? 4 : 0) | (d > level ? 8 : 0);
          if (idx === 0 || idx === 15) continue;

          const gx0 = (cols - 1) * i / (N - 1), gx1 = (cols - 1) * (i + 1) / (N - 1);
          const gz0 = (rows - 1) * j / (N - 1), gz1 = (rows - 1) * (j + 1) / (N - 1);
          const lerp = (p, q, vp, vq) => {
            const t = (level - vp) / ((vq - vp) || 1e-9);
            return { gx: p.gx + (q.gx - p.gx) * t, gz: p.gz + (q.gz - p.gz) * t };
          };
          const A = { gx: gx0, gz: gz0 }, B = { gx: gx1, gz: gz0 };
          const C = { gx: gx1, gz: gz1 }, D = { gx: gx0, gz: gz1 };
          const pts = [];
          if ((a > level) !== (b > level)) pts.push(lerp(A, B, a, b));
          if ((b > level) !== (c2 > level)) pts.push(lerp(B, C, b, c2));
          if ((c2 > level) !== (d > level)) pts.push(lerp(C, D, c2, d));
          if ((d > level) !== (a > level)) pts.push(lerp(D, A, d, a));
          if (pts.length >= 2) {
            const p1 = proj(pts[0].gx, pts[0].gz, level);
            const p2 = proj(pts[1].gx, pts[1].gz, level);
            ctx.beginPath();
            ctx.moveTo(p1.X, p1.Y);
            ctx.lineTo(p2.X, p2.Y);
            ctx.stroke();
          }
        }
      }
    }
  }

  // 色标
  const barX = 18, barW = 16, barH = H * 0.55, barY = H * 0.2;
  for (let i = 0; i < barH; i++) {
    const t = 1 - i / barH;
    const c = heat(field.min + (field.max - field.min) * t, field.min, field.max);
    ctx.fillStyle = css(c);
    ctx.fillRect(barX, barY + i, barW, 1);
  }
  ctx.strokeStyle = '#3a4553';
  ctx.strokeRect(barX, barY, barW, barH);
  ctx.fillStyle = '#c9d5e5'; ctx.font = '12px sans-serif'; ctx.textAlign = 'left';
  const unitStr = (state && state.fieldUnit) ? state.fieldUnit : '';
  ctx.fillText(field.max.toFixed(2) + ' ' + unitStr, barX + barW + 6, barY + 12);
  ctx.fillText(field.min.toFixed(2) + ' ' + unitStr, barX + barW + 6, barY + barH);
  ctx.fillStyle = '#6e7b8c';
  ctx.fillText('采样点 ' + (state.stats.frames) + ' 帧 · 等值线 ' + nLines, barX, barY - 8);
}

function drawChart(st) {
  if (!st) return;
  const ctx = chartCanvas.getContext('2d');
  const W = chartCanvas.width, H = chartCanvas.height;
  ctx.clearRect(0, 0, W, H);

  const hist = st.series || [];
  const fc = st.forecast || [];
  const all = hist.concat(fc);
  if (all.length < 2) return;

  const pad = 36;
  let min = Math.min(...all), max = Math.max(...all);
  if (max - min < 0.5) { max += 0.5; min -= 0.5; }

  const xOf = i => pad + (W - pad * 2) * i / (all.length - 1);
  const yOf = v => H - pad - (H - pad * 2) * (v - min) / (max - min);

  ctx.strokeStyle = '#2a3340';
  ctx.lineWidth = 1;
  for (let k = 0; k <= 4; k++) {
    const y = pad + (H - pad * 2) * k / 4;
    ctx.beginPath(); ctx.moveTo(pad, y); ctx.lineTo(W - pad, y); ctx.stroke();
    const val = max - (max - min) * k / 4;
    ctx.fillStyle = '#6e7b8c'; ctx.font = '11px sans-serif';
    ctx.fillText(val.toFixed(1), 4, y + 4);
  }

  ctx.strokeStyle = '#4da3ff';
  ctx.lineWidth = 2;
  ctx.beginPath();
  hist.forEach((v, i) => { i === 0 ? ctx.moveTo(xOf(i), yOf(v)) : ctx.lineTo(xOf(i), yOf(v)); });
  ctx.stroke();

  if (fc.length > 0) {
    ctx.strokeStyle = '#ffb454';
    ctx.setLineDash([5, 4]);
    ctx.beginPath();
    ctx.moveTo(xOf(hist.length - 1), yOf(hist[hist.length - 1]));
    fc.forEach((v, i) => ctx.lineTo(xOf(hist.length + i), yOf(v)));
    ctx.stroke();
    ctx.setLineDash([]);
  }

  ctx.font = '12px sans-serif';
  ctx.fillStyle = '#4da3ff'; ctx.fillRect(W - 150, 8, 20, 4);
  ctx.fillStyle = '#8b949e'; ctx.fillText('历史', W - 124, 16);
  ctx.fillStyle = '#ffb454'; ctx.fillRect(W - 60, 8, 20, 4);
  ctx.fillStyle = '#8b949e'; ctx.fillText('预测', W - 34, 16);
}

function drawStats(st) {
  const s = st.stats || {};
  const dirClass = s.direction === '上升' ? 'up' : (s.direction === '下降' ? 'down' : 'flat');
  statsEl.innerHTML = `
    <div class="kv">当前值 <b>${s.current.toFixed(2)}${st.fieldUnit || ""}</b></div>
    <div class="kv">5 分钟后 <b class="${dirClass}">${s.forecastEnd.toFixed(2)}${st.fieldUnit || ""}</b></div>
    <div class="kv">趋势 <b class="${dirClass}">${s.direction}</b></div>
    <div class="kv">总帧数 <b>${s.frames}</b></div>
    <div class="kv">丢帧 <b>${s.dropped}</b></div>
    <div class="kv muted">网格 ${st.rows}×${st.cols} · 预测器 ${s.predictor}</div>
  `;
  predEl.textContent = `温度范围 ${st.vmin.toFixed(2)} ~ ${st.vmax.toFixed(2)} °C`;
}

function drawVolume(vol) {
  const ctx = gridCanvas.getContext('2d');
  const W = gridCanvas.width, H = gridCanvas.height;
  ctx.clearRect(0, 0, W, H);
  if (!vol || !vol.any) {
    ctx.fillStyle = '#3a4553'; ctx.font = '14px sans-serif';
    ctx.fillText('该场暂无数据', W / 2 - 50, H / 2);
    return;
  }
  const nx = vol.nx, ny = vol.ny, nz = vol.nz;
  const cos = Math.cos(yaw), sin = Math.sin(yaw);
  const cx = W / 2, cy = H * 0.58;
  const scale = Math.min(W, H) * 0.32 * zoom;

  function proj(x, y, z) {
    // x,z ∈ [-1,1], y ∈ [0,1]
    const rx = x * cos - z * sin;
    const rz = x * sin + z * cos;
    return { X: cx + rx * scale, Y: cy + rz * scale * 0.55 - (y - 0.5) * scale * 0.9, depth: rz };
  }

  // 线框盒
  const corners = [
    [-1,0,-1],[1,0,-1],[1,0,1],[-1,0,1],
    [-1,1,-1],[1,1,-1],[1,1,1],[-1,1,1]
  ].map(c => proj(c[0], c[1], c[2]));
  ctx.strokeStyle = 'rgba(160,180,210,0.5)'; ctx.lineWidth = 1;
  const edges = [[0,1],[1,2],[2,3],[3,0],[4,5],[5,6],[6,7],[7,4],[0,4],[1,5],[2,6],[3,7]];
  for (const [a,b] of edges) { ctx.beginPath(); ctx.moveTo(corners[a].X, corners[a].Y); ctx.lineTo(corners[b].X, corners[b].Y); ctx.stroke(); }

  // 从远到近画水平切片
  const slices = [];
  for (let k = 0; k < nz; k++) {
    const y = nz > 1 ? k / (nz - 1) : 0.5;
    let depth = 0;
    const quads = [];
    for (let j = 0; j < ny - 1; j++) for (let i = 0; i < nx - 1; i++) {
      const v00 = vol.data[(k*ny + j)*nx + i], v10 = vol.data[(k*ny + j)*nx + i+1];
      const v11 = vol.data[(k*ny + (j+1))*nx + i+1], v01 = vol.data[(k*ny + (j+1))*nx + i];
      const avg = (v00+v10+v11+v01)/4;
      const gx0 = i/(nx-1)*2-1, gx1 = (i+1)/(nx-1)*2-1;
      const gz0 = j/(ny-1)*2-1, gz1 = (j+1)/(ny-1)*2-1;
      const p00 = proj(gx0,y,gz0), p10 = proj(gx1,y,gz0), p11 = proj(gx1,y,gz1), p01 = proj(gx0,y,gz1);
      depth += (p00.depth+p10.depth+p11.depth+p01.depth)/4;
      quads.push({avg, p00,p10,p11,p01});
    }
    slices.push({k, y, quads, depth: quads.length ? depth/quads.length : 0});
  }
  slices.sort((a,b) => a.depth - b.depth);

  const span = (vol.vmax - vol.vmin) || 1;
  for (const sl of slices) {
    for (const q of sl.quads) {
      const n = (q.avg - vol.vmin) / span;
      const c = heat(vol.vmin + n * span, vol.vmin, vol.vmax);
      ctx.beginPath();
      ctx.moveTo(q.p00.X, q.p00.Y); ctx.lineTo(q.p10.X, q.p10.Y);
      ctx.lineTo(q.p11.X, q.p11.Y); ctx.lineTo(q.p01.X, q.p01.Y);
      ctx.closePath();
      ctx.fillStyle = gba(,,,0.72);
      ctx.fill();
    }
  }

  // 色标
  const barX = 18, barW = 16, barH = H * 0.5, barY = H * 0.2;
  for (let i = 0; i < barH; i++) {
    const t = 1 - i / barH;
    const c = heat(vol.vmin + (vol.vmax - vol.vmin) * t, vol.vmin, vol.vmax);
    ctx.fillStyle = css(c);
    ctx.fillRect(barX, barY + i, barW, 1);
  }
  ctx.fillStyle = '#c9d5e5'; ctx.font = '12px sans-serif'; ctx.textAlign = 'left';
  ctx.fillText(vol.vmax.toFixed(2) + ' ' + (vol.fieldUnit||''), barX + barW + 6, barY + 12);
  ctx.fillText(vol.vmin.toFixed(2) + ' ' + (vol.fieldUnit||''), barX + barW + 6, barY + barH);
  ctx.fillStyle = '#9db4d0';
  ctx.fillText((vol.fieldLabel||'') + ' · ' + nx + '×' + ny + '×' + nz + ' 切片叠合', barX + barW + 6, barY - 10);
}

async function tick() {
  try {
    if (curView === '3d') {
      const rv = await fetch('/api/volume?field=' + encodeURIComponent(curField), { cache: 'no-store' });
      if (!rv.ok) throw new Error('HTTP ' + rv.status);
      const vol = await rv.json();
      connEl.textContent = '已连接 · 3D 切片视图';
      drawVolume(vol);
      return;
    }
    const r = await fetch('/api/state?field=' + encodeURIComponent(curField), { cache: 'no-store' });
    if (!r.ok) throw new Error('HTTP ' + r.status);
    state = await r.json();
    field = buildField(state);
    if (gridTitle) gridTitle.textContent = (state.fieldLabel || '') + '场（IDW 插值 + 等值线）';
    if (chartTitle) chartTitle.textContent = (state.fieldLabel || '') + '趋势与 5 分钟预测';
    if (fieldSel && state.fields) syncFieldOptions(state);
    connEl.textContent = '已连接 · 实时刷新中';
    drawField();
    drawChart(state);
    drawStats(state);
  } catch (e) {
    connEl.textContent = '连接断开，重试中…';
  }
}

// 交互
gridCanvas.addEventListener('pointerdown', e => {
  dragging = true; lastX = e.clientX;
  gridCanvas.setPointerCapture(e.pointerId);
});
gridCanvas.addEventListener('pointermove', e => {
  if (!dragging) return;
  const dx = e.clientX - lastX;
  lastX = e.clientX;
  yaw += dx * 0.01;
  drawField();
});
gridCanvas.addEventListener('pointerup', e => {
  dragging = false;
  try { gridCanvas.releasePointerCapture(e.pointerId); } catch (_) {}
});
gridCanvas.addEventListener('wheel', e => {
  e.preventDefault();
  zoom *= (e.deltaY > 0 ? 0.92 : 1.08);
  zoom = Math.max(0.4, Math.min(3.0, zoom));
  drawField();
}, { passive: false });

function syncFieldOptions(st) {
  for (const f of st.fields) {
    for (const opt of fieldSel.options) {
      if (opt.value === f.key) {
        opt.disabled = !f.has;
        if (!f.has && opt.textContent.indexOf('(无数据)') < 0) opt.textContent += ' (无数据)';
      }
    }
  }
}
viewSel.addEventListener('change', () => {
  curView = viewSel.value;
  tick();
});
fieldSel.addEventListener('change', () => {
  curField = fieldSel.value;
  tick();
});

loEl.addEventListener('input', () => { loVEl.textContent = loEl.value + '%'; drawField(); });
hiEl.addEventListener('input', () => { hiVEl.textContent = hiEl.value + '%'; drawField(); });
ncEl.addEventListener('input', () => { ncVEl.textContent = ncEl.value; drawField(); });

tick();
setInterval(tick, 1000);
</script>
</body>
</html>)HTML";
    return html;
}

} // namespace rk
