import socket from '@ohos.net.socket';
import { BusinessError } from '@ohos.base';
import hilog from '@ohos.hilog';
import image from '@ohos.multimedia.image';
import entry from 'libentry.so';
import { GralpDiscretePolicy } from '../ai/GralpDiscretePolicy';
import { GralpMetaJson, PolicyResult } from '../ai/PolicyTypes';

const LOG_TAG: string = 'RK3568Bridge';

// ============================================================
//  环境感知小车 —— 端侧应用
//   页面：模型 / 小车控制 / 地图（超声波/循迹） / 端侧 AI
//   数据：UDP 8888 收 Hi3861 的 JSON 帧，或模拟数据
//   地图：用 dist/ir_l/ir_r/servo_deg 构建局部地图；不新增端口
//   模型：8 个物理量场 → IDW 平滑插值 → 等值线 / 3D 切片 / 多场同屏
//   控制：TCP 5678 发送 0~4 / q（与 Hi3861 端协议一致）
// ============================================================

interface FieldMeta {
  key: string;
  label: string;
  unit: string;
}

const FIELD_META: FieldMeta[] = [
  { key: 'airT',   label: '空气温度', unit: '°C' },
  { key: 'airH',   label: '相对湿度', unit: '%RH' },
  { key: 'surfT',  label: '地表温度', unit: '°C' },
  { key: 'lux',    label: '照度', unit: 'lx' },
  { key: 'deltaT', label: '地表-气温差', unit: '°C' },
  { key: 'dewT',   label: '露点温度', unit: '°C' },
  { key: 'feelT',  label: '体感温度', unit: '°C' },
  { key: 'absH',   label: '绝对湿度', unit: 'g/m³' }
];

const NAV_LABELS: string[] = ['模型', '小车控制', '端侧 AI'];

const GRID_N: number = 5;
const CELLS: number = 25;
const DENSE_N: number = 26;
const FORECAST_STEPS: number = 300;   // 5 分钟（1 帧/秒）
const CONTOUR_LINES: number = 4;
const MAP_MAX_CM: number = 300;
const AI_GRID_RES_CM: number = 15;
const AI_GRID_W: number = 40;          // x: -300..300 cm
const AI_GRID_H: number = 20;          // y: 0..300 cm
const AI_CLEARANCE_CM: number = 20;
const AI_TARGET_MIN_CM: number = 20;    // 安全距离下限（原 60cm，改 20cm 适应狭窄场地）
const AI_TARGET_MAX_CM: number = 150;
const AI_LOOKAHEAD_CM: number = 40;
const AI_FRONT_STOP_CM: number = 20;    // 前方最小通行距离（原 35cm，改 20cm）
const AI_STALE_MS: number = 1500;
const AI_CMD_HOLD_MS: number = 300;
const AI_HEARTBEAT_MS: number = 500;
const AI_TICK_MS: number = 200;
const ENV_FEED_MIN_MS: number = 900;

class FrameMsg {
  v: number = 1;
  dev: string = '';
  seq: number = 0;
  ts: number = 0;
  airT: number = 0;
  airH: number = 0;
  surfT: number = -999;
  lux: number = -1;
  flag: number = 0;         // bit0 SHT40 / bit1 BH1750 / bit2 DS18B20 / bit3 超声波 / bit4 循迹
  // 可选：小车位置（网格坐标 0..4，单位=格）。缺省时按 seq 推算
  x: number = -1;
  z: number = -1;
  // 可选：地图字段（随现有 UDP 8888 JSON 帧上报）
  dist: number = -1;       // 超声波距离，cm；<=0 表示无回波
  ir_l: number = -1;       // 左循迹：0=黑线，1=白，-1=未知
  ir_r: number = -1;       // 右循迹：0=黑线，1=白，-1=未知
  servo_deg: number = -1;  // 舵机角度 0..180
}

class DenseField {
  n: number = 0;
  vals: number[] = [];
  min: number = 0;
  max: number = 0;
  any: boolean = false;
}

class VolumeData {
  nx: number = 0;
  ny: number = 0;
  nz: number = 0;
  data: number[] = [];
  min: number = 0;
  max: number = 0;
  any: boolean = false;
}

class ScreenPoint {
  x: number = 0;
  y: number = 0;
  depth: number = 0;
}

class QuadData {
  avg: number = 0;
  depth: number = 0;
  shade: number = 1;
  x0: number = 0;
  y0: number = 0;
  x1: number = 0;
  y1: number = 0;
  x2: number = 0;
  y2: number = 0;
  x3: number = 0;
  y3: number = 0;
}

// 透视相机：绕 Y 转 yaw、绕 X 转 pitch，正交（isometric）换成真正的透视投影
class OrbitCam {
  yaw: number = 0.6;
  pitch: number = 0.95;
  dist: number = 7.5;
  focal: number = 800;
  cx: number = 0;
  cy: number = 0;
  focusY: number = 0.55;

  project(x: number, y: number, z: number): ScreenPoint {
    const cyaw = Math.cos(this.yaw);
    const syaw = Math.sin(this.yaw);
    const cp = Math.cos(this.pitch);
    const sp = Math.sin(this.pitch);
    const x1 = x * cyaw - z * syaw;
    const z1 = x * syaw + z * cyaw;
    const yy = y - this.focusY;
    const y2 = yy * cp - z1 * sp;
    const z2 = yy * sp + z1 * cp;
    const depth = this.dist - z2;
    const p = new ScreenPoint();
    p.depth = depth;
    if (depth > 0.15) {
      p.x = this.cx + this.focal * x1 / depth;
      p.y = this.cy - this.focal * y2 / depth;
    } else {
      p.x = this.cx;
      p.y = this.cy;
    }
    return p;
  }
}

// ---------------- 基础工具 ----------------

function clamp01(n: number): number {
  if (n < 0) {
    return 0;
  }
  if (n > 1) {
    return 1;
  }
  return n;
}

function heatRgb(n: number): string {
  const t: number = clamp01(n);
  const stops: number[][] = [
    [0.00, 0, 0, 255],
    [0.25, 0, 255, 255],
    [0.50, 0, 255, 0],
    [0.75, 255, 255, 0],
    [1.00, 255, 0, 0]
  ];
  for (let i = 1; i < stops.length; i++) {
    if (t <= stops[i][0]) {
      const a = stops[i - 1];
      const b = stops[i];
      const k = (t - a[0]) / (b[0] - a[0]);
      const r = Math.round(a[1] + (b[1] - a[1]) * k);
      const g = Math.round(a[2] + (b[2] - a[2]) * k);
      const bl = Math.round(a[3] + (b[3] - a[3]) * k);
      return 'rgb(' + r + ',' + g + ',' + bl + ')';
    }
  }
  return 'rgb(255,0,0)';
}

function heatRgba(n: number, alpha: number): string {
  const t: number = clamp01(n);
  const stops: number[][] = [
    [0.00, 0, 0, 255],
    [0.25, 0, 255, 255],
    [0.50, 0, 255, 0],
    [0.75, 255, 255, 0],
    [1.00, 255, 0, 0]
  ];
  for (let i = 1; i < stops.length; i++) {
    if (t <= stops[i][0]) {
      const a = stops[i - 1];
      const b = stops[i];
      const k = (t - a[0]) / (b[0] - a[0]);
      const r = Math.round(a[1] + (b[1] - a[1]) * k);
      const g = Math.round(a[2] + (b[2] - a[2]) * k);
      const bl = Math.round(a[3] + (b[3] - a[3]) * k);
      return 'rgba(' + r + ',' + g + ',' + bl + ',' + alpha + ')';
    }
  }
  return 'rgba(255,0,0,' + alpha + ')';
}

function heatColor(v: number, mn: number, mx: number): string {
  const t: number = (mx - mn) > 1e-9 ? (v - mn) / (mx - mn) : 0.5;
  return heatRgb(t);
}

function heatRgbParts(n: number): number[] {
  const t: number = clamp01(n);
  const stops: number[][] = [
    [0.00, 0, 0, 255],
    [0.25, 0, 255, 255],
    [0.50, 0, 255, 0],
    [0.75, 255, 255, 0],
    [1.00, 255, 0, 0]
  ];
  for (let i = 1; i < stops.length; i++) {
    if (t <= stops[i][0]) {
      const a = stops[i - 1];
      const b = stops[i];
      const k = (t - a[0]) / (b[0] - a[0]);
      return [
        Math.round(a[1] + (b[1] - a[1]) * k),
        Math.round(a[2] + (b[2] - a[2]) * k),
        Math.round(a[3] + (b[3] - a[3]) * k)
      ];
    }
  }
  return [255, 0, 0];
}

function heatShaded(v: number, mn: number, mx: number, bright: number): string {
  const t = (mx - mn) > 1e-9 ? (v - mn) / (mx - mn) : 0.5;
  const c = heatRgbParts(t);
  let r = Math.round(c[0] * bright);
  let g = Math.round(c[1] * bright);
  let b = Math.round(c[2] * bright);
  if (r < 0) {
    r = 0;
  }
  if (r > 255) {
    r = 255;
  }
  if (g < 0) {
    g = 0;
  }
  if (g > 255) {
    g = 255;
  }
  if (b < 0) {
    b = 0;
  }
  if (b > 255) {
    b = 255;
  }
  return 'rgb(' + r + ',' + g + ',' + b + ')';
}

function dewPoint(t: number, rh: number): number {
  let r = rh;
  if (r <= 0) {
    r = 0.01;
  }
  if (r > 100) {
    r = 100;
  }
  const a = 17.62;
  const b = 243.12;
  const gamma = Math.log(r / 100) + a * t / (b + t);
  return b * gamma / (a - gamma);
}

function heatIndex(t: number, rh: number): number {
  if (t < 20) {
    return t;
  }
  const tf = t * 9 / 5 + 32;
  const hi = -42.379 + 2.04901523 * tf + 10.14333127 * rh
    - 0.22475541 * tf * rh - 0.00683783 * tf * tf
    - 0.05481717 * rh * rh + 0.00122874 * tf * tf * rh
    + 0.00085282 * tf * rh * rh - 0.00000199 * tf * tf * rh * rh;
  return (hi - 32) * 5 / 9;
}

function absHumidity(t: number, rh: number): number {
  const es = 6.112 * Math.exp(17.67 * t / (t + 243.5));
  return es * rh * 2.1674 / (273.15 + t);
}

// ---------------- IDW 插值 + 平滑 ----------------

function smoothGrid(vals: number[], n: number, passes: number): void {
  for (let p = 0; p < passes; p++) {
    const src: number[] = vals.slice();
    for (let j = 0; j < n; j++) {
      for (let i = 0; i < n; i++) {
        let sum = 0;
        let cnt = 0;
        for (let dj = -1; dj <= 1; dj++) {
          for (let di = -1; di <= 1; di++) {
            const ii = i + di;
            const jj = j + dj;
            if (ii < 0 || ii >= n || jj < 0 || jj >= n) {
              continue;
            }
            sum += src[jj * n + ii];
            cnt++;
          }
        }
        vals[j * n + i] = sum / cnt;
      }
    }
  }
}

function buildDense(rows: number, cols: number, vals: number[], has: boolean[], n: number): DenseField {
  const out = new DenseField();
  out.n = n;
  const px: number[] = [];
  const py: number[] = [];
  const pv: number[] = [];
  let any = false;
  let mn = 0;
  let mx = 0;
  let first = true;

  for (let r = 0; r < rows; r++) {
    for (let c = 0; c < cols; c++) {
      const idx = r * cols + c;
      if (has[idx]) {
        const v = vals[idx];
        px.push(c);
        py.push(r);
        pv.push(v);
        if (first) {
          mn = v;
          mx = v;
          first = false;
        } else {
          if (v < mn) {
            mn = v;
          }
          if (v > mx) {
            mx = v;
          }
        }
        any = true;
      }
    }
  }
  out.any = any;
  out.min = mn;
  out.max = mx;
  if (!any) {
    return out;
  }

  for (let j = 0; j < n; j++) {
    for (let i = 0; i < n; i++) {
      const x = (cols - 1) * i / (n - 1);
      const y = (rows - 1) * j / (n - 1);
      let num = 0;
      let den = 0;
      for (let p = 0; p < px.length; p++) {
        const dx = px[p] - x;
        const dy = py[p] - y;
        const d2 = dx * dx + dy * dy;
        if (d2 < 1e-9) {
          num = pv[p];
          den = 1;
          break;
        }
        const w = 1 / d2;
        num += w * pv[p];
        den += w;
      }
      out.vals.push(den > 0 ? num / den : 0);
    }
  }
  smoothGrid(out.vals, n, n >= 32 ? 2 : 1);
  return out;
}

function buildVolume(air: DenseField, surf: DenseField, nz: number): VolumeData {
  const vol = new VolumeData();
  vol.nx = air.n;
  vol.ny = air.n;
  vol.nz = nz;
  if (!air.any && !surf.any) {
    return vol;
  }
  const useSurf = surf.any;
  const useAir = air.any;
  const base = useAir ? air : surf;

  let mn = 0;
  let mx = 0;
  let first = true;
  for (let k = 0; k < nz; k++) {
    const t = nz > 1 ? k / (nz - 1) : 0;
    for (let p = 0; p < base.vals.length; p++) {
      let v = base.vals[p];
      if (useSurf && useAir) {
        v = surf.vals[p] * (1 - t) + air.vals[p] * t;
      }
      vol.data.push(v);
      if (first) {
        mn = v;
        mx = v;
        first = false;
      } else {
        if (v < mn) {
          mn = v;
        }
        if (v > mx) {
          mx = v;
        }
      }
    }
  }
  vol.min = mn;
  vol.max = mx;
  vol.any = true;
  return vol;
}

function forecastLinear(series: number[], steps: number): number[] {
  const out: number[] = [];
  const n = series.length;
  if (n < 2) {
    return out;
  }
  const m = n < 60 ? n : 60;
  const start = n - m;
  let sx = 0;
  let sy = 0;
  let sxy = 0;
  let sxx = 0;
  for (let i = 0; i < m; i++) {
    const x = i;
    const y = series[start + i];
    sx += x;
    sy += y;
    sxy += x * y;
    sxx += x * x;
  }
  const denom = m * sxx - sx * sx;
  const slope = denom !== 0 ? (m * sxy - sx * sy) / denom : 0;
  const intercept = (sy - slope * sx) / m;
  const lastX = m - 1;
  // 外推保护：限制在最近 60 帧波动范围的 1.5 倍以内，避免 5 分钟线性外推出现离谱数值
  let rmin = series[start];
  let rmax = series[start];
  for (let i = start; i < n; i++) {
    if (series[i] < rmin) {
      rmin = series[i];
    }
    if (series[i] > rmax) {
      rmax = series[i];
    }
  }
  const pad2 = Math.max((rmax - rmin) * 0.5, 0.5);
  const lo = rmin - pad2;
  const hi = rmax + pad2;
  for (let i = 1; i <= steps; i++) {
    let v = intercept + slope * (lastX + i);
    if (v < lo) {
      v = lo;
    }
    if (v > hi) {
      v = hi;
    }
    out.push(v);
  }
  return out;
}

// ---------------- 端侧 AI 轻量模型 ----------------

function comfortScore(t: number, h: number, lux: number, delta: number): number {
  const ts = clamp01(1 - Math.abs(t - 24) / 12);
  const hs = clamp01(1 - Math.abs(h - 50) / 45);
  let ls = 0.5;
  if (lux >= 150 && lux <= 800) {
    ls = 1;
  } else if (lux < 150) {
    ls = clamp01(lux / 150);
  } else {
    ls = clamp01(1 - (lux - 800) / 2000);
  }
  const ds = clamp01(1 - Math.abs(delta) / 20);
  return (ts * 0.4 + hs * 0.3 + ls * 0.2 + ds * 0.1) * 100;
}

function comfortLabel(score: number): string {
  if (score >= 80) {
    return '舒适';
  }
  if (score >= 60) {
    return '一般';
  }
  return '不适';
}

function anomalyZ(series: number[]): number {
  const n = series.length;
  if (n < 10) {
    return 0;
  }
  const m = n < 60 ? n : 60;
  const start = n - m;
  let mean = 0;
  for (let i = start; i < n; i++) {
    mean += series[i];
  }
  mean /= m;
  let vsum = 0;
  for (let i = start; i < n; i++) {
    const d = series[i] - mean;
    vsum += d * d;
  }
  const std = Math.sqrt(vsum / m);
  if (std < 1e-6) {
    return 0;
  }
  return (series[n - 1] - mean) / std;
}

// ---------------- 端侧 AI：线性代数 & 模型 ----------------

class Ar2Result {
  a1: number = 0;
  a2: number = 0;
  c: number = 0;
  next: number = 0;
  r2: number = 0;
  mae: number = 0;
  ok: boolean = false;
}

class MultiRegResult {
  coef: number[] = [];
  r2: number = 0;
  pred: number = 0;
  actual: number = 0;
  ok: boolean = false;
}

class ClassProb {
  label: string = '';
  prob: number = 0;
}

function solveLinearSystem(A: number[][], b: number[]): number[] {
  const n = b.length;
  const m: number[][] = [];
  for (let i = 0; i < n; i++) {
    const row: number[] = [];
    for (let j = 0; j < n; j++) {
      row.push(A[i][j]);
    }
    row.push(b[i]);
    m.push(row);
  }
  for (let col = 0; col < n; col++) {
    let piv = col;
    for (let r = col + 1; r < n; r++) {
      if (Math.abs(m[r][col]) > Math.abs(m[piv][col])) {
        piv = r;
      }
    }
    if (piv !== col) {
      const tmp = m[col];
      m[col] = m[piv];
      m[piv] = tmp;
    }
    const diag = m[col][col];
    if (Math.abs(diag) < 1e-12) {
      continue;
    }
    for (let r = col + 1; r < n; r++) {
      const f = m[r][col] / diag;
      if (f === 0) {
        continue;
      }
      for (let c2 = col; c2 <= n; c2++) {
        m[r][c2] -= f * m[col][c2];
      }
    }
  }
  const x: number[] = [];
  for (let i = 0; i < n; i++) {
    x.push(0);
  }
  for (let i = n - 1; i >= 0; i--) {
    let s = m[i][n];
    for (let j = i + 1; j < n; j++) {
      s -= m[i][j] * x[j];
    }
    const d = m[i][i];
    x[i] = Math.abs(d) > 1e-12 ? s / d : 0;
  }
  return x;
}

function fitAr2(series: number[]): Ar2Result {
  const res = new Ar2Result();
  const n = series.length;
  if (n < 12) {
    return res;
  }
  const W = n < 120 ? n - 2 : 120;
  const start = n - W;
  const A: number[][] = [[0, 0, 0], [0, 0, 0], [0, 0, 0]];
  const b: number[] = [0, 0, 0];
  let sumY = 0;
  let sumY2 = 0;
  let count = 0;
  for (let t = start; t < n; t++) {
    const xv: number[] = [series[t - 1], series[t - 2], 1];
    const y = series[t];
    for (let i = 0; i < 3; i++) {
      for (let j = 0; j < 3; j++) {
        A[i][j] += xv[i] * xv[j];
      }
      b[i] += xv[i] * y;
    }
    sumY += y;
    sumY2 += y * y;
    count++;
  }
  A[0][0] += 1e-4 * count;
  A[1][1] += 1e-4 * count;
  A[2][2] += 1e-4;
  const w = solveLinearSystem(A, b);
  let sse = 0;
  const meanY = sumY / count;
  for (let t = start; t < n; t++) {
    const pred = w[0] * series[t - 1] + w[1] * series[t - 2] + w[2];
    const e = series[t] - pred;
    sse += e * e;
  }
  const sst = sumY2 - count * meanY * meanY;
  res.a1 = w[0];
  res.a2 = w[1];
  res.c = w[2];
  res.r2 = sst > 1e-9 ? 1 - sse / sst : 0;
  res.mae = Math.sqrt(sse / count);
  res.next = w[0] * series[n - 1] + w[1] * series[n - 2] + w[2];
  res.ok = true;
  return res;
}

function fitDeltaRegression(airT: number[], airH: number[], lux: number[], deltaT: number[]): MultiRegResult {
  const res = new MultiRegResult();
  let m = airT.length;
  if (airH.length < m) {
    m = airH.length;
  }
  if (lux.length < m) {
    m = lux.length;
  }
  if (deltaT.length < m) {
    m = deltaT.length;
  }
  if (m < 20) {
    return res;
  }
  const W = m < 120 ? m : 120;
  const start = m - W;
  const A: number[][] = [[0, 0, 0, 0], [0, 0, 0, 0], [0, 0, 0, 0], [0, 0, 0, 0]];
  const b: number[] = [0, 0, 0, 0];
  let sumY = 0;
  let sumY2 = 0;
  for (let k = start; k < m; k++) {
    const xv: number[] = [airT[k] / 30, airH[k] / 100, lux[k] / 1000, 1];
    const y = deltaT[k];
    for (let i = 0; i < 4; i++) {
      for (let j = 0; j < 4; j++) {
        A[i][j] += xv[i] * xv[j];
      }
      b[i] += xv[i] * y;
    }
    sumY += y;
    sumY2 += y * y;
  }
  for (let i = 0; i < 4; i++) {
    A[i][i] += 0.01;
  }
  const coef = solveLinearSystem(A, b);
  let sse = 0;
  const meanY = sumY / W;
  for (let k = start; k < m; k++) {
    const pred = coef[0] * airT[k] / 30 + coef[1] * airH[k] / 100 + coef[2] * lux[k] / 1000 + coef[3];
    const e = deltaT[k] - pred;
    sse += e * e;
  }
  const sst = sumY2 - W * meanY * meanY;
  res.coef = coef;
  res.r2 = sst > 1e-9 ? 1 - sse / sst : 0;
  res.actual = deltaT[m - 1];
  res.pred = coef[0] * airT[m - 1] / 30 + coef[1] * airH[m - 1] / 100
    + coef[2] * lux[m - 1] / 1000 + coef[3];
  res.ok = true;
  return res;
}

function classifyEnv(t: number, h: number, lux: number, d: number): ClassProb[] {
  const labels: string[] = ['舒适', '偏热', '偏冷', '潮湿', '干燥', '强光'];
  const logits: number[] = [
    1.2 - 0.25 * Math.abs(t - 24) - 0.03 * Math.abs(h - 50) - 0.05 * Math.abs(d),
    0.3 + 0.5 * (t - 24) - 0.01 * Math.abs(h - 50),
    0.3 + 0.5 * (24 - t) - 0.01 * Math.abs(h - 50),
    0.3 + 0.08 * (h - 60) - 0.01 * Math.abs(t - 24),
    0.3 + 0.08 * (35 - h) - 0.01 * Math.abs(t - 24),
    0.2 + 0.001 * (lux - 900)
  ];
  let mx = logits[0];
  for (let i = 1; i < logits.length; i++) {
    if (logits[i] > mx) {
      mx = logits[i];
    }
  }
  let sum = 0;
  const ex: number[] = [];
  for (let i = 0; i < logits.length; i++) {
    const v = Math.exp(logits[i] - mx);
    ex.push(v);
    sum += v;
  }
  const out: ClassProb[] = [];
  for (let i = 0; i < labels.length; i++) {
    const cp = new ClassProb();
    cp.label = labels[i];
    cp.prob = sum > 0 ? ex[i] / sum : 0;
    out.push(cp);
  }
  out.sort((a: ClassProb, b: ClassProb): number => b.prob - a.prob);
  return out;
}

function barString(prob: number): string {
  const n = Math.round(clamp01(prob) * 16);
  let s = '';
  for (let i = 0; i < n; i++) {
    s += '█';
  }
  return s;
}

// ============================================================

@Entry
@Component
struct Index {
  @State pageIdx: number = 0;
  @State useNative: boolean = true;
  @State viewMode: string = 'field';      // field | volume | multi
  @State fieldIdx: number = 0;
  @State status: string = '正在启动…';
  @State simOn: boolean = true;
  @State currentText: string = '--';
  @State forecastText: string = '--';
  @State trendText: string = '--';
  @State trendColor: string = '#8b949e';
  @State framesText: string = '帧 0 · 丢 0';
  @State chartTitle: string = '空气温度趋势与 5 分钟预测';

  @State carIp: string = '192.168.43.100';
  @State carStatus: string = '未连接';
  @State carConnected: boolean = false;
  @State aiDriveOn: boolean = false;
  @State aiDriveStatus: string = 'AI 接管：未启动';
  @State aiController: string = 'astar';        // 'astar' | 'model' (GRALP)
  @State modelReady: boolean = false;
  @State modelStateText: string = 'GRALP 模型：未加载';
  @State modelInfoText: string = '';
  @State shadowText: string = '';

  // 地图（来自 UDP 8888 帧的可选字段）
  @State mapSourceText: string = '数据源：等待帧';
  @State mapInfoText: string = '舵机 --° · 距离 -- cm';
  @State mapLineText: string = '循迹：--';

  @State aiComfort: string = '--';
  @State aiComfortDetail: string = '';
  @State aiAnomaly: string = '--';
  @State aiRows: string[] = [];
  @State aiClassTop: string = '--';
  @State aiClassRows: string[] = [];
  @State aiEvents: string[] = [];
  @State aiStats: string[] = [];
  @State aiAdvice: string = '';
  @State aiArNext: string = '--';
  @State aiArDetail: string = '';
  @State aiMultiDetail: string = '';
  @State aiMultiMetrics: string = '';
  @State knnState: string = '等待采样';
  @State knnInfo: string = '需要 20 个有效参考样本';
  @State knnColor: string = '#94b6da';
  private knnWindow: number[][] = [];
  private knnSource: string = '';
  private knnTime: number = 0;

  private resetKnn(): void {
    this.knnWindow = [];
    this.knnTime = 0;
    this.knnState = '等待采样';
    this.knnInfo = '需要 20 个有效参考样本';
    this.knnColor = '#94b6da';
  }

  private detectKnn(f: FrameMsg, now: number, sim: boolean): void {
    const src = sim ? 'demo' : 'udp-' + f.dev;
    if (src !== this.knnSource || now - this.knnTime > 60000) {
      this.resetKnn();
    }
    this.knnSource = src;
    this.knnTime = now;
    let mask = f.flag & 7;
    if (!Number.isFinite(f.airT) || !Number.isFinite(f.airH) || f.airT < -80 || f.airH < 0 || f.airH > 100) {
      mask &= ~1;
    }
    if (!Number.isFinite(f.surfT) || f.surfT < -100) { mask &= ~4; }
    if (!Number.isFinite(f.lux) || f.lux < 0) { mask &= ~2; }
    if (mask === 0) {
      this.knnState = '无有效环境数据';
      this.knnInfo = '请检查传感器及有效位 flag，当前帧不参与学习';
      this.knnColor = '#ffc077';
      return;
    }
    const point: number[] = [f.airT / 0.5, f.airH / 2, f.surfT / 0.5,
      Math.log(1 + Math.max(0, f.lux)) / 0.15, mask];
    const bits: number[] = [1, 1, 4, 2];
    const names: string[] = ['气温', '湿度', '地表温度', '光照'];
    const ds: number[] = [];
    let nearest = Number.MAX_VALUE;
    let reason = '';
    for (let n = 0; n < this.knnWindow.length; n++) {
      const q = this.knnWindow[n];
      if ((q[4] & mask) !== mask) { continue; }
      let sum = 0;
      let biggest = 0;
      let label = '';
      for (let j = 0; j < 4; j++) {
        if ((mask & bits[j]) === 0) { continue; }
        const diff = point[j] - q[j];
        sum += diff * diff;
        if (Math.abs(diff) > biggest) {
          biggest = Math.abs(diff);
          label = names[j] + (diff > 0 ? '偏高' : '偏低');
        }
      }
      if (sum < nearest) { nearest = sum; reason = label; }
      ds.push(Math.sqrt(sum));
    }
    ds.sort((a: number, b: number) => a - b);
    const ready = ds.length >= 20;
    const alarm = ready && ds[4] >= 5;
    this.knnState = !ready ? '学习中' : alarm ? '异常 · ' + reason : '正常';
    this.knnColor = !ready ? '#8bc5ff' : alarm ? '#ff9a79' : '#64e5bf';
    this.knnInfo = ready ? '可比样本 ' + ds.length + '    距离 ' + ds[4].toFixed(2)
      + ' / 阈值 5' + (alarm ? '    暂停学习' : '') : '参考样本 ' + (ds.length + 1) + ' / 20';
    if (!alarm) {
      if (this.knnWindow.length >= 128) { this.knnWindow.shift(); }
      this.knnWindow.push(point);
    }
  }

  @State aiModelSummary: string = '';

  private gridCtx: CanvasRenderingContext2D = new CanvasRenderingContext2D(new RenderingContextSettings(true));
  private chartCtx: CanvasRenderingContext2D = new CanvasRenderingContext2D(new RenderingContextSettings(true));
  private mapCtx: CanvasRenderingContext2D = new CanvasRenderingContext2D(new RenderingContextSettings(true));

  private gridVals: number[][] = [];
  private gridHas: boolean[][] = [];
  private series: number[][] = [];
  private trail: number[] = [];
  private camYaw: number = 0.6;
  private camPitch: number = 0.95;
  private dragX: number = 0;
  private dragY: number = 0;
  private frames: number = 0;
  private lastSeq: number = 0;
  private lostCount: number = 0;
  private udp: socket.UDPSocket | null = null;
  private tcp: socket.TCPSocket | null = null;
  private simTimer: number = -1;
  private simTick: number = 0;
  private mapReady: boolean = false;
  private mapDist: number[] = [];
  private mapIrL: number = -1;
  private mapIrR: number = -1;
  private mapCurAngle: number = -1;
  private mapCurDist: number = -1;
  private mapHasData: boolean = false;
  private mapSourceSim: boolean = true;
  private lastEnvFeedMs: number = 0;
  private skippedEnvFrames: number = 0;
  private aiDriveTimer: number = -1;
  private mapLastRealMs: number = 0;
  private mapRealSerial: number = 0;
  private aiLastPlanSerial: number = -1;
  private aiLastCmd: string = '';
  private aiLastCmdAt: number = 0;
  private aiPathX: number[] = [];
  private aiPathY: number[] = [];
  private aiGoalX: number = 0;
  private aiGoalY: number = 0;
  private aiPlanCmd: string = '4';
  private ready: boolean = false;
  private eventLog: string[] = [];
  private lastEventFrame: number = -100;
  private lastAirT: number = -1;
  private nativeBusy: boolean = false;
  private nativePending: boolean = false;
  private policy: GralpDiscretePolicy = new GralpDiscretePolicy();
  private modelConfThreshold: number = 0.5;
  private shadowTotal: number = 0;
  private shadowAgree: number = 0;
  private modelLastCmd: string = '';
  private modelLastProb: number = 0;
  private modelLastMs: number = 0;

  aboutToAppear(): void {
    for (let i = 0; i < FIELD_META.length; i++) {
      const vals: number[] = [];
      const has: boolean[] = [];
      for (let k = 0; k < CELLS; k++) {
        vals.push(0);
        has.push(false);
      }
      this.gridVals.push(vals);
      this.gridHas.push(has);
      this.series.push([]);
    }
    this.mapDist = [];
    for (let i = 0; i <= 180; i++) {
      this.mapDist.push(-1);
    }
    this.startUdp();
    this.startSim();
    this.startAiDriveTimer();
    this.initGralpModel();
  }

  aboutToDisappear(): void {
    if (this.simTimer >= 0) {
      clearInterval(this.simTimer);
      this.simTimer = -1;
    }
    if (this.aiDriveTimer >= 0) {
      clearInterval(this.aiDriveTimer);
      this.aiDriveTimer = -1;
    }
    this.aiDriveOn = false;
    this.aiDriveClearPath();
    if (this.udp !== null) {
      const u = this.udp;
      this.udp = null;
      u.close();
    }
    if (this.tcp !== null) {
      const t = this.tcp;
      this.tcp = null;
      t.close();
    }
  }

  // ---------------- 数据接收 ----------------

  private async startUdp(): Promise<void> {
    try {
      const udp = socket.constructUDPSocketInstance();
      this.udp = udp;
      const addr: socket.NetAddress = { address: '0.0.0.0', port: 8888, family: 1 };
      await udp.bind(addr);
      udp.on('message', (info: socket.SocketMessageInfo) => {
        this.onUdpMessage(info);
      });
      this.status = 'UDP:8888 监听中';
      hilog.info(0x0000, LOG_TAG, 'UDP bind 8888 ok');
    } catch (e) {
      const err = e as BusinessError;
      this.status = 'UDP 启动失败 ' + String(err.code);
      hilog.error(0x0000, LOG_TAG, 'UDP bind failed code=%{public}d', err.code);
    }
  }

  private onUdpMessage(info: socket.SocketMessageInfo): void {
    const bytes = new Uint8Array(info.message);
    let text = '';
    for (let i = 0; i < bytes.length; i++) {
      text += String.fromCharCode(bytes[i]);
    }
    this.handleFrameJson(text);
  }

  private handleFrameJson(text: string): void {
    try {
      const f = JSON.parse(text) as FrameMsg;
      if (f.seq <= 0) {
        return;
      }
      if (this.simOn) {
        this.simOn = false;
        hilog.info(0x0000, LOG_TAG, 'real UDP frame received, simulation off');
      }
      this.processFrame(f, false);
    } catch (e) {
      // 非 JSON 帧，忽略
    }
  }

  private processFrame(f: FrameMsg, simulated: boolean): void {
    const hasTH = (f.flag & 1) !== 0;
    const surfOk = (f.flag & 4) !== 0 && f.surfT > -900;
    const luxOk = (f.flag & 2) !== 0 && f.lux >= 0;
    const vals: number[] = [
      f.airT,
      f.airH,
      f.surfT,
      f.lux,
      f.surfT - f.airT,
      dewPoint(f.airT, f.airH),
      heatIndex(f.airT, f.airH),
      absHumidity(f.airT, f.airH)
    ];
    const valids: boolean[] = [
      hasTH, hasTH, surfOk, luxOk, surfOk && hasTH,
      hasTH, hasTH, hasTH
    ];
    // 位置：帧里带 x/z（网格坐标 0..4）就用，否则按已喂入环境帧数推算格子
    // 高频地图帧不会把 3D 地图的格子推进得比 1 Hz 环境采样更快
    let cell = (this.frames + 1) % CELLS;
    if (f.x >= 0 && f.z >= 0) {
      const xi = Math.round(f.x);
      const zi = Math.round(f.z);
      if (xi >= 0 && xi < GRID_N && zi >= 0 && zi < GRID_N) {
        cell = zi * GRID_N + xi;
      }
    }
    this.updateMap(f);
    const now = Date.now();
    const isSim = simulated;
    const hasEnv = typeof f.airT === 'number' && typeof f.airH === 'number';
    let shouldFeed = false;
    if (hasEnv) {
      if (isSim) {
        shouldFeed = true;
      } else if (now - this.lastEnvFeedMs >= ENV_FEED_MIN_MS) {
        shouldFeed = true;
      }
    }
    if (shouldFeed || !hasEnv) { this.detectKnn(f, now, simulated); }
    if (shouldFeed) {
      this.lastEnvFeedMs = now;
      this.feed(vals, valids, f.seq, cell);
    } else {
      if (!isSim) {
        this.skippedEnvFrames++;
      }
      if (this.pageIdx === 1 && this.mapReady) {
        this.drawMap();
      }
    }
  }

  private feed(vals: number[], valids: boolean[], seq: number, cell: number): void {
    const idx = cell;
    for (let i = 0; i < FIELD_META.length; i++) {
      this.gridVals[i][idx] = vals[i];
      this.gridHas[i][idx] = valids[i];
      if (valids[i]) {
        const s = this.series[i];
        s.push(vals[i]);
        if (s.length > 600) {
          s.shift();
        }
      }
    }
    this.trail.push(idx);
    if (this.trail.length > 150) {
      this.trail.shift();
    }
    this.frames++;
    if (this.lastSeq > 0 && seq > this.lastSeq + 1) {
      let gap = seq - this.lastSeq - 1;
      if (this.skippedEnvFrames > 0) {
        const skipped = Math.min(gap, this.skippedEnvFrames);
        gap -= skipped;
        this.skippedEnvFrames -= skipped;
      }
      this.lostCount += gap;
    }
    this.skippedEnvFrames = 0;
    if (seq > this.lastSeq) {
      this.lastSeq = seq;
    }
    this.framesText = '帧 ' + this.frames + ' · 丢 ' + this.lostCount;
    if (this.frames === 1 || this.frames % 30 === 0) {
      hilog.info(0x0000, LOG_TAG, 'frames=%{public}d seq=%{public}d', this.frames, seq);
    }
    this.redraw();
  }

  // ---------------- 地图：超声波/循迹 ----------------

  private mapLineDesc(l: number, r: number): string {
    if (l === 0 && r === 0) {
      return '双黑（可能压线）';
    }
    if (l === 0 && r === 1) {
      return '左黑右白（线偏左）';
    }
    if (l === 1 && r === 0) {
      return '左白右黑（线偏右）';
    }
    if (l === 1 && r === 1) {
      return '双白（未检测到线）';
    }
    return '--';
  }

  private resetMapState(): void {
    for (let i = 0; i < this.mapDist.length; i++) {
      this.mapDist[i] = -1;
    }
    this.mapHasData = false;
    this.mapIrL = -1;
    this.mapIrR = -1;
    this.mapCurAngle = -1;
    this.mapCurDist = -1;
    this.mapLineText = '循迹：--';
  }

  private clearMap(): void {
    if (this.aiDriveOn) {
      this.aiDriveStop('AI 停止：地图已清空', true);
    }
    this.resetMapState();
    this.mapInfoText = '舵机 --° · 距离 -- cm';
    this.mapSourceText = this.simOn ? '数据源：模拟采样' : '地图数据：等待新帧';
    this.redraw();
  }

  private updateMap(f: FrameMsg): void {
    const hasDist = typeof f.dist === 'number';
    const hasIr = typeof f.ir_l === 'number' && typeof f.ir_r === 'number';
    if (!hasDist && !hasIr) {
      // 旧版小车帧没有地图字段：清空，避免遗留模拟数据冒充实时数据
      this.resetMapState();
      this.mapSourceText = '数据源：当前帧无地图字段';
      this.mapInfoText = '等待小车端上报 dist / ir_l / ir_r / servo_deg';
      return;
    }
    const sim = f.dev === 'sim';
    if (sim !== this.mapSourceSim) {
      this.resetMapState();
      this.mapSourceSim = sim;
    }
    this.mapSourceText = sim ? '数据源：模拟采样' : '数据源：UDP 8888 实时';
    if (hasDist) {
      let angle = 90;
      if (typeof f.servo_deg === 'number' && f.servo_deg >= 0 && f.servo_deg <= 180) {
        angle = Math.round(f.servo_deg);
      }
      this.mapCurAngle = angle;
      const dist = f.dist;
      if (dist > 0) {
        this.mapDist[angle] = dist;
        this.mapCurDist = dist;
        this.mapInfoText = '舵机 ' + angle + '° · 距离 ' + dist.toFixed(1) + ' cm';
        this.mapHasData = true;
      } else {
        this.mapDist[angle] = -1;
        this.mapCurDist = -1;
        this.mapInfoText = '舵机 ' + angle + '° · 无回波';
      }
    } else {
      this.mapCurAngle = -1;
      this.mapCurDist = -1;
      this.mapInfoText = '等待小车端上报 dist / servo_deg';
    }
    if (hasIr) {
      const l = f.ir_l;
      const r = f.ir_r;
      if ((l === 0 || l === 1) && (r === 0 || r === 1)) {
        this.mapIrL = l;
        this.mapIrR = r;
        this.mapLineText = '循迹：' + this.mapLineDesc(l, r);
        this.mapHasData = true;
      } else {
        this.mapIrL = -1;
        this.mapIrR = -1;
        this.mapLineText = '循迹：--';
      }
    } else {
      this.mapIrL = -1;
      this.mapIrR = -1;
      this.mapLineText = '循迹：--';
    }
    if (!sim && hasDist) {
      this.mapLastRealMs = Date.now();
      this.mapRealSerial++;
    }
  }

  private mapPointColor(dist: number): string {
    let t = dist / MAP_MAX_CM;
    if (t < 0) {
      t = 0;
    }
    if (t > 1) {
      t = 1;
    }
    const r = Math.round(255 + (77 - 255) * t);
    const g = Math.round(107 + (163 - 107) * t);
    const b = Math.round(94 + (255 - 94) * t);
    return 'rgb(' + r + ',' + g + ',' + b + ')';
  }

  private drawIrDot(ctx: CanvasRenderingContext2D, x: number, y: number, value: number, label: string): void {
    ctx.beginPath();
    ctx.arc(x, y, 7, 0, 2 * Math.PI);
    if (value === 0) {
      ctx.fillStyle = '#0b0e13';
    } else if (value === 1) {
      ctx.fillStyle = '#e6edf5';
    } else {
      ctx.fillStyle = '#3a4553';
    }
    ctx.fill();
    ctx.strokeStyle = '#6e7b8c';
    ctx.lineWidth = 1;
    ctx.stroke();
    ctx.fillStyle = '#9db4d0';
    ctx.font = '10px sans-serif';
    ctx.fillText(label, x - 5, y + 20);
  }

  private drawMap(): void {
    const ctx = this.mapCtx;
    const W = ctx.width;
    const H = ctx.height;
    if (W <= 0 || H <= 0 || this.mapDist.length < 181) {
      return;
    }
    const cx = W / 2;
    const oy = H * 0.82;
    const R = Math.min(W * 0.42, H * 0.72);
    if (R <= 0) {
      return;
    }
    ctx.clearRect(0, 0, W, H);
    ctx.fillStyle = '#0b0e13';
    ctx.fillRect(0, 0, W, H);

    // 半透明半圆底图
    ctx.beginPath();
    ctx.arc(cx, oy, R, Math.PI, 2 * Math.PI);
    ctx.closePath();
    ctx.fillStyle = 'rgba(16, 31, 49, 0.82)';
    ctx.fill();

    // 细网格：25 cm 距离环 + 15° 方向线
    for (let cm = 25; cm <= MAP_MAX_CM; cm += 25) {
      const rr = R * cm / MAP_MAX_CM;
      const major = cm % 100 === 0;
      ctx.strokeStyle = major ? '#30445c' : '#1d2b3e';
      ctx.lineWidth = major ? 1.4 : 1;
      ctx.beginPath();
      ctx.arc(cx, oy, rr, Math.PI, 2 * Math.PI);
      ctx.stroke();
    }
    for (let deg = 0; deg <= 180; deg += 15) {
      const rad = deg * Math.PI / 180;
      ctx.strokeStyle = deg % 30 === 0 ? '#24364b' : '#172436';
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.moveTo(cx, oy);
      ctx.lineTo(cx - R * Math.cos(rad), oy - R * Math.sin(rad));
      ctx.stroke();
    }

    // 收集当前已有回波的方向
    const sampleAngles: number[] = [];
    const sampleDists: number[] = [];
    for (let deg = 0; deg <= 180; deg++) {
      const d = this.mapDist[deg];
      if (d > 0) {
        sampleAngles.push(deg);
        sampleDists.push(d);
      }
    }

    // 连续采样段：填充可通行区域并描出障碍轮廓
    let runStart = 0;
    while (runStart < sampleAngles.length) {
      let runEnd = runStart;
      while (runEnd + 1 < sampleAngles.length
        && sampleAngles[runEnd + 1] - sampleAngles[runEnd] <= 40) {
        runEnd++;
      }
      if (runEnd > runStart) {
        ctx.beginPath();
        ctx.moveTo(cx, oy);
        for (let k = runStart; k < runEnd; k++) {
          const a0 = sampleAngles[k];
          const a1 = sampleAngles[k + 1];
          const d0 = sampleDists[k];
          const d1 = sampleDists[k + 1];
          const startA = (k === runStart) ? a0 : a0 + 1;
          for (let a = startA; a <= a1; a++) {
            const ratio = (a - a0) / (a1 - a0);
            const d = d0 + (d1 - d0) * ratio;
            const rr = Math.min(d, MAP_MAX_CM) * R / MAP_MAX_CM;
            const rad = a * Math.PI / 180;
            ctx.lineTo(cx - rr * Math.cos(rad), oy - rr * Math.sin(rad));
          }
        }
        ctx.closePath();
        ctx.fillStyle = 'rgba(48, 112, 182, 0.30)';
        ctx.fill();

        ctx.beginPath();
        let first = true;
        for (let k = runStart; k < runEnd; k++) {
          const a0 = sampleAngles[k];
          const a1 = sampleAngles[k + 1];
          const d0 = sampleDists[k];
          const d1 = sampleDists[k + 1];
          const startA = (k === runStart) ? a0 : a0 + 1;
          for (let a = startA; a <= a1; a++) {
            const ratio = (a - a0) / (a1 - a0);
            const d = d0 + (d1 - d0) * ratio;
            const rr = Math.min(d, MAP_MAX_CM) * R / MAP_MAX_CM;
            const rad = a * Math.PI / 180;
            const px = cx - rr * Math.cos(rad);
            const py = oy - rr * Math.sin(rad);
            if (first) {
              ctx.moveTo(px, py);
              first = false;
            } else {
              ctx.lineTo(px, py);
            }
          }
        }
        ctx.strokeStyle = 'rgba(90, 167, 255, 0.18)';
        ctx.lineWidth = 8;
        ctx.stroke();
        ctx.strokeStyle = '#80c1ff';
        ctx.lineWidth = 2;
        ctx.stroke();
      }
      runStart = runEnd + 1;
    }

    // 每个实测方向的回波点
    for (let i = 0; i < sampleAngles.length; i++) {
      const a = sampleAngles[i];
      const d = sampleDists[i];
      const rr = Math.min(d, MAP_MAX_CM) * R / MAP_MAX_CM;
      const rad = a * Math.PI / 180;
      const px = cx - rr * Math.cos(rad);
      const py = oy - rr * Math.sin(rad);
      ctx.fillStyle = this.mapPointColor(d);
      ctx.beginPath();
      ctx.arc(px, py, 3.5, 0, 2 * Math.PI);
      ctx.fill();
    }

    // 外圈刻度 + 角度文字
    ctx.strokeStyle = '#3a4c64';
    ctx.lineWidth = 1;
    for (let deg = 0; deg <= 180; deg += 5) {
      const rad = deg * Math.PI / 180;
      const len = deg % 30 === 0 ? 11 : (deg % 15 === 0 ? 7 : 4);
      ctx.beginPath();
      ctx.moveTo(cx - R * Math.cos(rad), oy - R * Math.sin(rad));
      ctx.lineTo(cx - (R + len) * Math.cos(rad), oy - (R + len) * Math.sin(rad));
      ctx.stroke();
    }
    ctx.fillStyle = '#8ea8c7';
    ctx.font = '10px sans-serif';
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    for (let deg = 0; deg <= 180; deg += 30) {
      const rad = deg * Math.PI / 180;
      const lr = R + 18;
      let label = deg + '°';
      if (deg === 0) {
        label = '左 0°';
      } else if (deg === 90) {
        label = '前 90°';
      } else if (deg === 180) {
        label = '右 180°';
      }
      ctx.fillText(label, cx - lr * Math.cos(rad), oy - lr * Math.sin(rad));
    }

    // 距离环标注
    ctx.textAlign = 'left';
    ctx.textBaseline = 'alphabetic';
    ctx.fillStyle = '#7d92ad';
    for (let cm = 100; cm <= MAP_MAX_CM; cm += 100) {
      const rr = R * cm / MAP_MAX_CM;
      ctx.fillText((cm / 100).toFixed(0) + ' m', cx + 7, oy - rr + 11);
    }

    // 当前扫描方向：半透明扇区 + 虚线 + 白圈
    if (this.mapCurAngle >= 0) {
      const angle = this.mapCurAngle;
      const ca = angle * Math.PI / 180;
      const beamR = this.mapCurDist > 0
        ? R * Math.min(this.mapCurDist, MAP_MAX_CM) / MAP_MAX_CM
        : R;
      let angleLo = angle - 2.5;
      let angleHi = angle + 2.5;
      if (angleLo < 0) {
        angleLo = 0;
      }
      if (angleHi > 180) {
        angleHi = 180;
      }
      const lo = angleLo * Math.PI / 180;
      const hi = angleHi * Math.PI / 180;
      ctx.beginPath();
      ctx.moveTo(cx, oy);
      ctx.lineTo(cx - beamR * Math.cos(lo), oy - beamR * Math.sin(lo));
      ctx.lineTo(cx - beamR * Math.cos(hi), oy - beamR * Math.sin(hi));
      ctx.closePath();
      ctx.fillStyle = 'rgba(77, 163, 255, 0.16)';
      ctx.fill();

      ctx.strokeStyle = '#4da3ff';
      ctx.lineWidth = 1;
      ctx.setLineDash([5, 4]);
      ctx.beginPath();
      ctx.moveTo(cx, oy);
      ctx.lineTo(cx - R * Math.cos(ca), oy - R * Math.sin(ca));
      ctx.stroke();
      ctx.setLineDash([]);
      if (this.mapCurDist > 0) {
        const cr = R * Math.min(this.mapCurDist, MAP_MAX_CM) / MAP_MAX_CM;
        const px = cx - cr * Math.cos(ca);
        const py = oy - cr * Math.sin(ca);
        ctx.strokeStyle = '#ffffff';
        ctx.lineWidth = 2;
        ctx.beginPath();
        ctx.arc(px, py, 7, 0, 2 * Math.PI);
        ctx.stroke();
        ctx.lineWidth = 1;
      }
    }

    // AI 规划的局部路径（绿色）与目标点
    if (this.aiPathX.length > 0) {
      const pxScale = R / MAP_MAX_CM;
      ctx.beginPath();
      ctx.moveTo(cx, oy);
      for (let i = 0; i < this.aiPathX.length; i++) {
        ctx.lineTo(cx + this.aiPathX[i] * pxScale, oy - this.aiPathY[i] * pxScale);
      }
      ctx.strokeStyle = 'rgba(77, 255, 190, 0.20)';
      ctx.lineWidth = 8;
      ctx.stroke();
      ctx.strokeStyle = '#4dffbe';
      ctx.lineWidth = 2.5;
      ctx.stroke();
      const gx = cx + this.aiGoalX * pxScale;
      const gy = oy - this.aiGoalY * pxScale;
      ctx.strokeStyle = '#4dffbe';
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.arc(gx, gy, 6, 0, 2 * Math.PI);
      ctx.stroke();
      ctx.beginPath();
      ctx.moveTo(gx - 10, gy);
      ctx.lineTo(gx + 10, gy);
      ctx.moveTo(gx, gy - 10);
      ctx.lineTo(gx, gy + 10);
      ctx.stroke();
      ctx.lineWidth = 1;
    }

    // 小车车头（地图原点，朝前=上）与左右循迹点
    ctx.fillStyle = '#2f6df6';
    ctx.beginPath();
    ctx.moveTo(cx, oy - 14);
    ctx.lineTo(cx - 11, oy + 10);
    ctx.lineTo(cx, oy + 4);
    ctx.lineTo(cx + 11, oy + 10);
    ctx.closePath();
    ctx.fill();
    this.drawIrDot(ctx, cx - 34, oy + 30, this.mapIrL, '左循迹');
    this.drawIrDot(ctx, cx + 34, oy + 30, this.mapIrR, '右循迹');

    if (sampleAngles.length === 0) {
      ctx.fillStyle = '#8ea8c7';
      ctx.font = '12px sans-serif';
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      ctx.fillText('等待地图数据：dist / ir_l / ir_r / servo_deg', cx, Math.max(24, oy - R * 0.5));
      ctx.textAlign = 'left';
      ctx.textBaseline = 'alphabetic';
    }
  }

  private startSim(): void {
    this.simTimer = setInterval(() => {
      if (!this.simOn) {
        if (this.knnTime > 0 && Date.now() - this.knnTime > 10000) {
          this.knnState = '数据中断';
          this.knnInfo = '超过 10 秒没有收到数据';
          this.knnColor = '#ffc077';
        }
        return;
      }
      const t = this.simTick;
      this.simTick++;
      const f = new FrameMsg();
      f.v = 1;
      f.dev = 'sim';
      f.seq = t + 1;
      f.ts = 1000 * (t + 1);
      // 模拟 "小车按网格走一圈" 的空间分布，比纯粹的时间正弦更像真实场
      const idx = (t + 1) % CELLS;
      const row = Math.floor(idx / GRID_N);
      const col = idx % GRID_N;
      f.x = col;
      f.z = row;
      const tt = t * 0.15;
      f.airT = 24.0 + 1.5 * Math.sin(col * 1.1 + row * 0.4)
        + 1.0 * Math.cos(row * 0.9) + 2.0 * Math.sin(t / 60.0) + 0.2 * Math.sin(t * 0.7);
      f.airH = 55.0 + 6.0 * Math.sin(col * 0.8 - row * 0.5)
        + 3.0 * Math.cos(row * 0.6) + 4.0 * Math.sin(t / 70.0);
      f.surfT = 30.0 + 3.0 * Math.sin(col * 1.0 + row * 0.3)
        + 1.0 * Math.cos(row * 0.5) + 2.5 * Math.sin(t / 50.0);
      f.lux = 400.0 + 60.0 * Math.sin(col * 0.9 + tt * 0.05)
        + 25.0 * Math.cos(row * 0.7) + 40.0 * Math.sin(t / 80.0);
      // 地图模拟采样：15° 步进、13 个方向覆盖 0..180°（每帧一个角度）
      const ang = (t % 13) * 15;
      const rad = ang * Math.PI / 180;
      const dist = 120.0 + 80.0 * Math.cos(rad) + 20.0 * Math.sin(t / 9.0);
      f.dist = Math.max(20.0, Math.min(295.0, dist));
      f.servo_deg = ang;
      const irPhase = t % 6;
      f.ir_l = (irPhase === 0 || irPhase === 1 || irPhase === 5) ? 0 : 1;
      f.ir_r = (irPhase === 0 || irPhase === 3 || irPhase === 5) ? 0 : 1;
      f.flag = 1 | 2 | 4 | 8 | 16;
      this.processFrame(f, true);
    }, 1000);
  }

  // ---------------- 小车控制（TCP 5678） ----------------

  private async toggleCarLink(): Promise<void> {
    if (this.carConnected) {
      this.disconnectCar();
      return;
    }
    this.carStatus = '连接中…';
    try {
      const tcp = socket.constructTCPSocketInstance();
      this.tcp = tcp;
      const addr: socket.NetAddress = { address: this.carIp, port: 5678, family: 1 };
      const opts: socket.TCPConnectOptions = { address: addr, timeout: 3000 };
      await tcp.connect(opts);
      tcp.on('message', (info: socket.SocketMessageInfo) => {
        this.carStatus = '小车在线 · ' + this.carIp;
      });
      tcp.on('close', () => {
        if (this.aiDriveOn) {
          this.aiDriveStop('AI 停止：TCP 连接断开', false);
        }
        this.carConnected = false;
        this.carStatus = '连接已断开';
      });
      this.carConnected = true;
      this.carStatus = '已连接 ' + this.carIp + ':5678';
      hilog.info(0x0000, LOG_TAG, 'car connected');
    } catch (e) {
      this.carConnected = false;
      const err = e as BusinessError;
      this.carStatus = '连接失败 code=' + String(err.code);
      hilog.error(0x0000, LOG_TAG, 'car connect failed code=%{public}d', err.code);
    }
  }

  private disconnectCar(): void {
    if (this.aiDriveOn) {
      this.aiDriveStop('AI 停止：主动断开', false);
    }
    if (this.tcp !== null) {
      const t = this.tcp;
      this.tcp = null;
      t.close();
    }
    this.carConnected = false;
    this.carStatus = '未连接';
  }

  private sendCarRaw(cmd: string, fromAi: boolean): boolean {
    if (!this.carConnected || this.tcp === null) {
      if (!fromAi) {
        this.carStatus = '请先连接小车';
      }
      return false;
    }
    const tcp = this.tcp;
    const opts: socket.TCPSendOptions = { data: cmd };
    tcp.send(opts).then(() => {
      if (!fromAi) {
        this.carStatus = '已发送 ' + cmd + ' · ' + this.cmdName(cmd);
      }
    }).catch((err: BusinessError) => {
      if (fromAi) {
        this.aiDriveOn = false;
        this.aiDriveClearPath();
        this.aiDriveStatus = 'AI 停止：命令发送失败';
        if (this.pageIdx === 1 && this.mapReady) {
          this.drawMap();
        }
      } else {
        this.carStatus = '发送失败 code=' + String(err.code);
      }
    });
    return true;
  }

  private carCmd(cmd: string): void {
    if (this.aiDriveOn && cmd !== 'q') {
      this.aiDriveStop('AI 退出：手动接管', false);
    }
    if (!this.carConnected || this.tcp === null) {
      this.carStatus = '请先连接小车';
      return;
    }
    this.sendCarRaw(cmd, false);
  }

  private cmdName(cmd: string): string {
    if (cmd === '0') {
      return '前进';
    }
    if (cmd === '1') {
      return '后退';
    }
    if (cmd === '2') {
      return '左转';
    }
    if (cmd === '3') {
      return '右转';
    }
    if (cmd === '4') {
      return '停止';
    }
    if (cmd === 'q') {
      return '立即采样';
    }
    return '';
  }

  // ---------------- AI 接管：局部 A* 规划 + 避障规则 ----------------

  // ---------------- GRALP 离散策略模型（M4 接入） ----------------
  private bytesToAscii(bytes: Uint8Array): string {
    let s = '';
    for (let i = 0; i < bytes.length; i++) {
      s += String.fromCharCode(bytes[i]);
    }
    return s;
  }

  private initGralpModel(): void {
    try {
      const rm = getContext(this).resourceManager;
      const pBytes = rm.getRawFileContentSync('models/gralp_discrete_v1/policy_v1.json');
      const mBytes = rm.getRawFileContentSync('models/gralp_discrete_v1/meta.json');
      const err = this.policy.loadFromText(this.bytesToAscii(pBytes), this.bytesToAscii(mBytes));
      if (err.length === 0 && this.policy.isLoaded()) {
        const meta = this.policy.getMeta();
        this.modelReady = true;
        if (meta !== null) {
          this.modelConfThreshold = meta.confidence_threshold;
          this.modelStateText = 'GRALP 模型：已加载 (' + meta.feature_version + ' · 指纹 ' + meta.weights_fingerprint + ')';
        } else {
          this.modelStateText = 'GRALP 模型：已加载';
        }
      } else {
        this.modelReady = false;
        this.modelStateText = 'GRALP 模型：加载失败 · ' + err;
      }
    } catch (e) {
      this.modelReady = false;
      this.modelStateText = 'GRALP 模型：读取失败（rawfile 缺失）';
    }
    hilog.info(0x0000, LOG_TAG, 'gralp model: %{public}s ready=%{public}d', this.modelStateText, this.modelReady ? 1 : 0);
  }

  /** obs35-v1：13 rays + 13 valid + goal sin/cos/dist + prev action one-hot(0/2/3/4) + prev_age + map_age */
  private buildModelObs(dense: number[], target: number[]): number[] {
    const obs: number[] = [];
    for (let i = 0; i < 35; i++) {
      obs.push(0);
    }
    for (let i = 0; i < 13; i++) {
      const d = dense[15 * i];
      if (d > 0) {
        let t = d / 300.0;
        if (t > 1) {
          t = 1;
        }
        if (t < 0) {
          t = 0;
        }
        obs[i] = t;
        obs[13 + i] = 1;
      } else {
        obs[i] = 1;
        obs[13 + i] = 0;
      }
    }
    const theta = (target[0] - 90.0) * Math.PI / 180.0;
    obs[26] = Math.sin(theta);
    obs[27] = Math.cos(theta);
    let gd = target[1] / 150.0;
    if (gd > 1) {
      gd = 1;
    }
    if (gd < 0) {
      gd = 0;
    }
    obs[28] = gd;
    const cmds: string[] = ['0', '2', '3', '4'];
    const prevIdx = cmds.indexOf(this.aiLastCmd);
    const now = Date.now();
    if (prevIdx >= 0) {
      obs[29 + prevIdx] = 1;
      let age = (now - this.aiLastCmdAt) / 1000.0;
      if (age < 0) {
        age = 0;
      }
      if (age > 1) {
        age = 1;
      }
      obs[33] = age;
    } else {
      obs[33] = 1;
    }
    let ma = (now - this.mapLastRealMs) / 1500.0;
    if (ma < 0) {
      ma = 0;
    }
    if (ma > 1) {
      ma = 1;
    }
    obs[34] = ma;
    return obs;
  }

  private startAiDriveTimer(): void {
    if (this.aiDriveTimer >= 0) {
      return;
    }
    this.aiDriveTimer = setInterval(() => {
      this.aiDriveTick();
    }, AI_TICK_MS);
  }

  private aiDriveClearPath(): void {
    this.aiPathX = [];
    this.aiPathY = [];
    this.aiGoalX = 0;
    this.aiGoalY = 0;
    this.aiPlanCmd = '4';
  }

  private aiDrivePause(reason: string): void {
    this.aiDriveClearPath();
    this.aiDriveStatus = reason;
    if (this.pageIdx === 1 && this.mapReady) {
      this.drawMap();
    }
  }

  private aiDriveStart(): void {
    if (this.aiDriveOn) {
      return;
    }
    if (!this.carConnected || this.tcp === null) {
      this.aiDriveStatus = 'AI 未启动：请先连接小车 TCP';
      return;
    }
    if (this.simOn) {
      this.aiDriveStatus = 'AI 未启动：当前为模拟数据，需实时地图帧';
      return;
    }
    const now = Date.now();
    if (this.mapLastRealMs <= 0 || now - this.mapLastRealMs > AI_STALE_MS) {
      this.aiDriveStatus = 'AI 未启动：等待实时地图字段';
      return;
    }
    this.aiDriveOn = true;
    this.aiDriveClearPath();
    this.aiLastPlanSerial = -1;
    this.aiLastCmd = '4';
    this.aiLastCmdAt = now;
    this.aiDriveStatus = 'AI 接管中：启动…';
    this.sendCarRaw('4', true);
    hilog.info(0x0000, LOG_TAG, 'ai drive start');
  }

  private aiDriveStop(reason: string, sendStop: boolean): void {
    const wasOn = this.aiDriveOn;
    this.aiDriveOn = false;
    this.aiDriveClearPath();
    this.aiLastCmd = '';
    if (sendStop) {
      this.aiLastCmd = '4';
      this.aiLastCmdAt = Date.now();
      this.sendCarRaw('4', true);
    }
    if (wasOn || reason.length > 0) {
      this.aiDriveStatus = reason;
    }
    if (this.pageIdx === 1 && this.mapReady) {
      this.drawMap();
    }
    if (wasOn) {
      hilog.info(0x0000, LOG_TAG, 'ai drive stop');
    }
  }

  private aiDriveDenseScan(): number[] {
    const dense: number[] = [];
    for (let i = 0; i <= 180; i++) {
      dense.push(-1);
    }
    const angles: number[] = [];
    const dists: number[] = [];
    for (let deg = 0; deg <= 180; deg++) {
      const d = this.mapDist[deg];
      if (d > 0) {
        angles.push(deg);
        dists.push(d);
      }
    }
    for (let i = 0; i < angles.length; i++) {
      dense[angles[i]] = dists[i];
      if (i + 1 < angles.length && angles[i + 1] - angles[i] <= 40) {
        const a0 = angles[i];
        const a1 = angles[i + 1];
        const d0 = dists[i];
        const d1 = dists[i + 1];
        for (let a = a0 + 1; a < a1; a++) {
          dense[a] = d0 + (d1 - d0) * ((a - a0) / (a1 - a0));
        }
      }
    }
    return dense;
  }

  private aiDriveCellX(ix: number): number {
    return -AI_GRID_RES_CM * AI_GRID_W / 2 + (ix + 0.5) * AI_GRID_RES_CM;
  }

  private aiDriveCellY(iy: number): number {
    return (iy + 0.5) * AI_GRID_RES_CM;
  }

  private aiDriveBuildGrid(dense: number[]): number[] {
    const grid: number[] = [];
    for (let iy = 0; iy < AI_GRID_H; iy++) {
      const y = this.aiDriveCellY(iy);
      for (let ix = 0; ix < AI_GRID_W; ix++) {
        const x = this.aiDriveCellX(ix);
        const r = Math.sqrt(x * x + y * y);
        if (r > MAP_MAX_CM) {
          grid.push(0);
          continue;
        }
        let deg = Math.atan2(y, -x) * 180 / Math.PI;
        if (deg < 0) {
          deg = 0;
        }
        if (deg > 180) {
          deg = 180;
        }
        const di = Math.round(deg);
        const lim = dense[di];
        if (lim > 0 && r <= lim - AI_CLEARANCE_CM) {
          grid.push(1);
        } else {
          grid.push(0);
        }
      }
    }
    return grid;
  }

  private aiDriveNearestFreeCell(grid: number[], x: number, y: number, radiusCm: number): number {
    let best = -1;
    let bestD2 = radiusCm * radiusCm + 1;
    for (let iy = 0; iy < AI_GRID_H; iy++) {
      for (let ix = 0; ix < AI_GRID_W; ix++) {
        const idx = iy * AI_GRID_W + ix;
        if (grid[idx] !== 1) {
          continue;
        }
        const cx = this.aiDriveCellX(ix);
        const cy = this.aiDriveCellY(iy);
        const dx = cx - x;
        const dy = cy - y;
        const d2 = dx * dx + dy * dy;
        if (d2 < bestD2) {
          bestD2 = d2;
          best = idx;
        }
      }
    }
    return best;
  }

  private aiDriveTarget(dense: number[]): number[] {
    let bestScore = -1e9;
    let bestDeg = -1;
    let bestDist = 0;
    for (let deg = 30; deg <= 150; deg++) {
      const d = dense[deg];
      if (d <= 0) {
        continue;
      }
      const free = d - AI_CLEARANCE_CM;
      if (free < AI_TARGET_MIN_CM) {
        continue;
      }
      const td = Math.min(free, AI_TARGET_MAX_CM);
      const score = td - Math.abs(deg - 90) * 0.35;
      if (score > bestScore) {
        bestScore = score;
        bestDeg = deg;
        bestDist = td;
      }
    }
    if (bestDeg < 0) {
      return [];
    }
    const rad = bestDeg * Math.PI / 180;
    return [bestDeg, bestDist, -bestDist * Math.cos(rad), bestDist * Math.sin(rad)];
  }

  private aiDriveFindPath(grid: number[], start: number, goal: number): number[] {
    const total = AI_GRID_W * AI_GRID_H;
    const g: number[] = [];
    const parent: number[] = [];
    const closed: boolean[] = [];
    for (let i = 0; i < total; i++) {
      g.push(1e9);
      parent.push(-1);
      closed.push(false);
    }
    if (grid[start] !== 1 || grid[goal] !== 1) {
      return [];
    }
    g[start] = 0;
    const open: number[] = [start];
    const goalX = goal % AI_GRID_W;
    const goalY = Math.floor(goal / AI_GRID_W);
    const dirX: number[] = [-1, 0, 1, -1, 1, -1, 0, 1];
    const dirY: number[] = [-1, -1, -1, 0, 0, 1, 1, 1];
    while (open.length > 0) {
      let bestIdx = 0;
      let bestF = 1e18;
      for (let i = 0; i < open.length; i++) {
        const node = open[i];
        const nx = node % AI_GRID_W;
        const ny = Math.floor(node / AI_GRID_W);
        const hx = nx - goalX;
        const hy = ny - goalY;
        const f = g[node] + Math.sqrt(hx * hx + hy * hy) * AI_GRID_RES_CM;
        if (f < bestF) {
          bestF = f;
          bestIdx = i;
        }
      }
      const cur = open[bestIdx];
      open.splice(bestIdx, 1);
      if (cur === goal) {
        const path: number[] = [];
        let p = cur;
        while (p >= 0) {
          path.push(p);
          p = parent[p];
        }
        path.reverse();
        return path;
      }
      if (closed[cur]) {
        continue;
      }
      closed[cur] = true;
      const cx = cur % AI_GRID_W;
      const cy = Math.floor(cur / AI_GRID_W);
      for (let k = 0; k < 8; k++) {
        const nx = cx + dirX[k];
        const ny = cy + dirY[k];
        if (nx < 0 || nx >= AI_GRID_W || ny < 0 || ny >= AI_GRID_H) {
          continue;
        }
        const ni = ny * AI_GRID_W + nx;
        if (grid[ni] !== 1 || closed[ni]) {
          continue;
        }
        if (dirX[k] !== 0 && dirY[k] !== 0) {
          if (grid[cy * AI_GRID_W + nx] !== 1 || grid[ny * AI_GRID_W + cx] !== 1) {
            continue;
          }
        }
        const step = (dirX[k] !== 0 && dirY[k] !== 0)
          ? AI_GRID_RES_CM * 1.41421356 : AI_GRID_RES_CM;
        const ng = g[cur] + step;
        if (ng < g[ni]) {
          g[ni] = ng;
          parent[ni] = cur;
          if (open.indexOf(ni) < 0) {
            open.push(ni);
          }
        }
      }
    }
    return [];
  }

  private aiDriveCommandForPath(xs: number[], ys: number[]): string {
    if (xs.length < 2) {
      return '4';
    }
    let lookX = 0;
    let lookY = 0;
    let found = false;
    for (let i = 0; i < xs.length; i++) {
      const r = Math.sqrt(xs[i] * xs[i] + ys[i] * ys[i]);
      if (r >= AI_LOOKAHEAD_CM) {
        lookX = xs[i];
        lookY = ys[i];
        found = true;
        break;
      }
    }
    if (!found) {
      lookX = xs[xs.length - 1];
      lookY = ys[ys.length - 1];
    }
    const heading = Math.atan2(lookX, lookY) * 180 / Math.PI;
    if (heading < -25) {
      return '2';
    }
    if (heading > 25) {
      return '3';
    }
    return '0';
  }

  private aiDrivePlan(): void {
    const dense = this.aiDriveDenseScan();
    let known = 0;
    for (let i = 0; i <= 180; i++) {
      if (dense[i] > 0) {
        known++;
      }
    }
    if (known < 46) {
      this.aiDrivePause('AI 暂停：地图覆盖不足');
      return;
    }
    const grid = this.aiDriveBuildGrid(dense);
    const start = this.aiDriveNearestFreeCell(grid, 0, 0, 20);
    if (start < 0) {
      this.aiDrivePause('AI 暂停：车辆周围空间不足');
      return;
    }
    const target = this.aiDriveTarget(dense);
    if (target.length < 4) {
      this.aiDrivePause('AI 暂停：前方无安全目标');
      return;
    }
    const targetDeg = target[0];
    const targetDist = target[1];
    const goal = this.aiDriveNearestFreeCell(grid, target[2], target[3], 45);
    if (goal < 0) {
      this.aiDrivePause('AI 暂停：目标不可达');
      return;
    }
    if (goal === start) {
      this.aiDrivePause('AI 暂停：目标过近');
      return;
    }
    const path = this.aiDriveFindPath(grid, start, goal);
    if (path.length < 2) {
      this.aiDrivePause('AI 暂停：找不到安全路径');
      return;
    }
    let frontMin = 1e9;
    let frontOk = true;
    for (let deg = 75; deg <= 105; deg++) {
      const d = dense[deg];
      if (d <= 0) {
        frontOk = false;
        break;
      }
      if (d < frontMin) {
        frontMin = d;
      }
    }
    if (!frontOk || frontMin < AI_FRONT_STOP_CM) {
      this.aiDrivePause('AI 暂停：前方空间不足');
      return;
    }
    const xs: number[] = [];
    const ys: number[] = [];
    for (let i = 0; i < path.length; i++) {
      const idx = path[i];
      const ix = idx % AI_GRID_W;
      const iy = Math.floor(idx / AI_GRID_W);
      xs.push(this.aiDriveCellX(ix));
      ys.push(this.aiDriveCellY(iy));
    }
    const astarCmd = this.aiDriveCommandForPath(xs, ys);
    let finalCmd = astarCmd;
    let modelNote = '';
    let fallback = '';
    if (this.modelReady && this.policy.isLoaded() && target.length >= 4) {
      const obs = this.buildModelObs(dense, target);
      const t0 = Date.now();
      const res = this.policy.infer(obs, 0);
      const lat = Date.now() - t0;
      res.latencyMs = lat;
      this.modelLastCmd = res.cmd;
      this.modelLastProb = res.topProb;
      this.modelLastMs = lat;
      this.modelInfoText = this.cmdName(res.cmd) + ' ' + (res.topProb * 100).toFixed(0) + '% · ' + lat + 'ms';
      if (this.aiController === 'model') {
        // 安全门控（§5.4）：只允许 0/2/3/4；低置信度/超时/非法动作/前方门控拒绝 → 强制 4
        if (lat > 50) {
          fallback = '推理超时强制停车';
        } else if (res.topProb < this.modelConfThreshold) {
          fallback = '低置信度强制停车';
        } else if (res.cmd !== '0' && res.cmd !== '2' && res.cmd !== '3' && res.cmd !== '4') {
          fallback = '非法动作强制停车';
        } else if (astarCmd === '4') {
          fallback = 'A* 无可执行方向强制停车';
        } else {
          finalCmd = res.cmd;
          modelNote = ' · 置信 ' + (res.topProb * 100).toFixed(0) + '% · ' + lat + 'ms';
        }
        if (fallback.length > 0) {
          finalCmd = '4';
          this.aiPlanCmd = '4';
          this.aiDriveStatus = 'AI接管中(GRALP)：强制停车 · ' + fallback;
          hilog.info(0x0000, LOG_TAG, 'gralp fallback: %{public}s', fallback);
        }
      } else {
        // A* 控制时：模型影子运行，只统计建议一致率，不参与控制
        this.shadowTotal++;
        if (res.cmd === astarCmd) {
          this.shadowAgree++;
        }
        this.shadowText = '影子一致 ' + this.shadowAgree + '/' + this.shadowTotal
          + ' (' + (100 * this.shadowAgree / this.shadowTotal).toFixed(0) + '%)';
      }
    }
    if (fallback.length > 0) {
      this.aiDrivePause(this.aiDriveStatus);
      return;
    }
    if (finalCmd === '4' && astarCmd === '4') {
      this.aiDrivePause('AI 暂停：无可执行方向');
      return;
    }
    let pathLen = 0;
    for (let i = 1; i < xs.length; i++) {
      const dx = xs[i] - xs[i - 1];
      const dy = ys[i] - ys[i - 1];
      pathLen += Math.sqrt(dx * dx + dy * dy);
    }
    this.aiPathX = xs;
    this.aiPathY = ys;
    this.aiGoalX = xs[xs.length - 1];
    this.aiGoalY = ys[ys.length - 1];
    this.aiPlanCmd = finalCmd;
    const ctrlLabel = this.aiController === 'model' ? 'GRALP' : 'A*';
    this.aiDriveStatus = 'AI接管中(' + ctrlLabel + ')：' + this.cmdName(finalCmd) + ' · 目标 '
      + targetDeg + '°/' + Math.round(targetDist) + 'cm · ' + ctrlLabel + ' ' + Math.round(pathLen) + 'cm'
      + (this.aiController === 'model' ? modelNote : '');
    if (this.pageIdx === 1 && this.mapReady) {
      this.drawMap();
    }
  }

  private aiDriveTick(): void {
    if (!this.aiDriveOn) {
      return;
    }
    if (!this.carConnected || this.tcp === null) {
      this.aiDriveStop('AI 停止：TCP 未连接', false);
      return;
    }
    if (this.simOn) {
      this.aiDriveStop('AI 停止：切换到模拟数据', true);
      return;
    }
    const now = Date.now();
    if (this.mapLastRealMs <= 0 || now - this.mapLastRealMs > AI_STALE_MS) {
      this.aiDriveStop('AI 停止：实时地图字段超时', true);
      return;
    }
    if (this.aiLastPlanSerial !== this.mapRealSerial) {
      this.aiDrivePlan();
      this.aiLastPlanSerial = this.mapRealSerial;
    }
    let desired = this.aiPlanCmd;
    if (this.aiPathX.length === 0) {
      desired = '4';
    }
    const canChange = desired !== this.aiLastCmd
      && (desired === '4' || this.aiLastCmd === '4' || this.aiLastCmd === ''
        || now - this.aiLastCmdAt >= AI_CMD_HOLD_MS);
    const heartbeat = this.aiLastCmd !== '' && now - this.aiLastCmdAt >= AI_HEARTBEAT_MS;
    if (this.aiLastCmd === '' || canChange || heartbeat) {
      if (this.sendCarRaw(desired, true)) {
        this.aiLastCmd = desired;
        this.aiLastCmdAt = now;
      } else {
        this.aiDriveStop('AI 停止：命令发送失败', false);
      }
    }
  }

  // ---------------- 状态/统计 ----------------

  private redraw(): void {
    this.updateAi();
    if (this.pageIdx === 1) {
      if (this.mapReady) {
        this.drawMap();
      }
      return;
    }
    if (this.pageIdx !== 0 || !this.ready) {
      return;
    }
    const t0 = Date.now();
    const meta = FIELD_META[this.fieldIdx];
    this.chartTitle = meta.label + '趋势与 5 分钟预测';
    this.updateStats();
    this.drawGrid();
    this.drawChart();
    if (this.frames === 0 || this.frames % 10 === 0) {
      hilog.info(0x0000, LOG_TAG, 'redraw ms=%{public}d', Date.now() - t0);
    }
  }

  private updateStats(): void {
    const meta = FIELD_META[this.fieldIdx];
    const s = this.series[this.fieldIdx];
    if (s.length === 0) {
      this.currentText = '--';
      this.forecastText = '--';
      this.trendText = '--';
      this.trendColor = '#8b949e';
      return;
    }
    const cur = s[s.length - 1];
    const fc = forecastLinear(s, FORECAST_STEPS);
    let end = cur;
    if (fc.length > 0) {
      end = fc[fc.length - 1];
    }
    const diff = end - cur;
    const eps = Math.max(Math.abs(cur) * 0.002, 0.01);
    if (diff > eps) {
      this.trendText = '上升';
      this.trendColor = '#ff6b5e';
    } else if (diff < -eps) {
      this.trendText = '下降';
      this.trendColor = '#4da3ff';
    } else {
      this.trendText = '平稳';
      this.trendColor = '#8b949e';
    }
    this.currentText = cur.toFixed(2) + meta.unit;
    this.forecastText = end.toFixed(2) + meta.unit;
  }

  private updateAi(): void {
    const t0 = Date.now();
    const airT = this.series[0];
    if (airT.length < 8) {
      this.aiComfort = '等待数据…';
      this.aiComfortDetail = '';
      this.aiAnomaly = '等待数据…';
      this.aiRows = [];
      this.aiClassTop = '等待数据…';
      this.aiClassRows = [];
      this.aiEvents = ['等待数据…'];
      this.aiStats = [];
      this.aiAdvice = '';
      this.aiArNext = '--';
      this.aiArDetail = '';
      this.aiMultiDetail = '';
      this.aiMultiMetrics = '';
      this.aiModelSummary = '等待数据…';
      return;
    }
    const t = airT[airT.length - 1];
    const h = this.series[1].length > 0 ? this.series[1][this.series[1].length - 1] : 0;
    const lux = this.series[3].length > 0 ? this.series[3][this.series[3].length - 1] : 0;
    const delta = this.series[4].length > 0 ? this.series[4][this.series[4].length - 1] : 0;

    // 1) 舒适度
    const score = comfortScore(t, h, lux, delta);
    this.aiComfort = score.toFixed(0) + ' 分 · ' + comfortLabel(score);
    this.aiComfortDetail = '温度 ' + t.toFixed(1) + '°C，湿度 ' + h.toFixed(0)
      + '%RH，照度 ' + lux.toFixed(0) + ' lx';

    // 2) 5 分钟预测（线性回归）
    const rows: string[] = [];
    for (let i = 0; i < FIELD_META.length; i++) {
      const s = this.series[i];
      if (s.length >= 2) {
        const fc = forecastLinear(s, FORECAST_STEPS);
        const cur = s[s.length - 1];
        const end = fc.length > 0 ? fc[fc.length - 1] : cur;
        rows.push(FIELD_META[i].label + '  ' + cur.toFixed(2) + ' → ' + end.toFixed(2)
          + ' ' + FIELD_META[i].unit);
      }
    }
    this.aiRows = rows;

    // 3) AR(2) 一步预测（在线最小二乘，作用于当前选中的场）
    const ar = fitAr2(this.series[this.fieldIdx]);
    const meta = FIELD_META[this.fieldIdx];
    if (ar.ok) {
      this.aiArNext = '下一帧 ' + ar.next.toFixed(2) + ' ' + meta.unit;
      this.aiArDetail = 'a1=' + ar.a1.toFixed(3) + '  a2=' + ar.a2.toFixed(3)
        + '  c=' + ar.c.toFixed(3) + '  ·  R²=' + ar.r2.toFixed(3)
        + '  ·  RMSE=' + ar.mae.toFixed(3);
    } else {
      this.aiArNext = '样本不足';
      this.aiArDetail = '';
    }

    // 4) 多元回归：ΔT ← (airT/30, airH/100, lux/1000, 1)
    const mr = fitDeltaRegression(this.series[0], this.series[1], this.series[3], this.series[4]);
    if (mr.ok) {
      this.aiMultiDetail = 'ΔT ≈ ' + mr.coef[0].toFixed(2) + '·(T/30) + '
        + mr.coef[1].toFixed(2) + '·(H/100) + ' + mr.coef[2].toFixed(3) + '·(Lux/1000) + '
        + mr.coef[3].toFixed(2);
      this.aiMultiMetrics = 'R²=' + mr.r2.toFixed(3) + '  ·  本次预测 '
        + mr.pred.toFixed(2) + '°C，实际 ' + mr.actual.toFixed(2) + '°C';
    } else {
      this.aiMultiDetail = '样本不足';
      this.aiMultiMetrics = '';
    }

    // 5) softmax 判别
    const probs = classifyEnv(t, h, lux, delta);
    if (probs.length > 0) {
      this.aiClassTop = probs[0].label + ' ' + (probs[0].prob * 100).toFixed(0) + '%';
      const clsRows: string[] = [];
      for (let i = 0; i < probs.length; i++) {
        clsRows.push(probs[i].label + '  ' + (probs[i].prob * 100).toFixed(0) + '%  '
          + barString(probs[i].prob));
      }
      this.aiClassRows = clsRows;
    }

    // 6) 异常检测
    const evts: string[] = [];
    const arrs: number[][] = [this.series[0], this.series[1], this.series[3], this.series[4]];
    const names: string[] = ['空气温度', '相对湿度', '照度', '地表-温差'];
    for (let i = 0; i < arrs.length; i++) {
      const s = arrs[i];
      if (s.length >= 20) {
        const z = anomalyZ(s);
        if (Math.abs(z) > 3) {
          evts.push(names[i] + ' z=' + z.toFixed(1));
        }
      }
    }
    if (this.lastAirT >= 0 && Math.abs(t - this.lastAirT) > 1.5) {
      evts.push('空气温度跳变 ' + (t - this.lastAirT).toFixed(2) + '°C');
    }
    this.lastAirT = t;
    if (evts.length > 0 && this.frames - this.lastEventFrame >= 5) {
      this.eventLog.push('帧' + this.frames + ': ' + evts[0]);
      if (this.eventLog.length > 6) {
        this.eventLog.shift();
      }
      this.lastEventFrame = this.frames;
    }
    this.aiEvents = this.eventLog.length > 0 ? this.eventLog.slice() : ['近期无异常事件'];
    this.aiAnomaly = evts.length > 0 ? evts[0] : '正常';

    // 7) 特征统计
    const stats: string[] = [];
    for (let i = 0; i < FIELD_META.length; i++) {
      stats.push(this.statLine(i));
    }
    this.aiStats = stats;

    // 8) 综合建议
    let advice = '';
    if (probs.length > 0) {
      const top = probs[0].label;
      if (top === '偏热') {
        advice = '温度偏高，建议加强通风或遮阳';
      } else if (top === '偏冷') {
        advice = '温度偏低，注意保温';
      } else if (top === '潮湿') {
        advice = '湿度偏高，注意防潮除湿';
      } else if (top === '干燥') {
        advice = '空气干燥，注意加湿';
      } else if (top === '强光') {
        advice = '照度偏高，注意遮光';
      } else {
        advice = '环境整体舒适，保持当前运行状态';
      }
    }
    if (this.series[0].length >= 30) {
      const fc = forecastLinear(this.series[0], FORECAST_STEPS);
      if (fc.length > 0) {
        const diff = fc[fc.length - 1] - this.series[0][this.series[0].length - 1];
        if (diff > 0.5) {
          advice += '；未来 5 分钟气温预计上升约 ' + diff.toFixed(1) + '°C';
        } else if (diff < -0.5) {
          advice += '；未来 5 分钟气温预计下降约 ' + (-diff).toFixed(1) + '°C';
        } else {
          advice += '；未来 5 分钟气温基本平稳';
        }
      }
    }
    if (evts.length > 0) {
      advice += '；检测到 ' + evts[0] + '，建议检查传感器';
    }
    this.aiAdvice = advice;

    // 9) 模型摘要
    this.aiModelSummary = '样本 ' + this.frames + ' · 窗口 60 帧 · 推理耗时 '
      + (Date.now() - t0) + ' ms';
  }

  private statLine(i: number): string {
    const s = this.series[i];
    const meta = FIELD_META[i];
    if (s.length === 0) {
      return meta.label + '  --';
    }
    const m = s.length < 60 ? s.length : 60;
    const start = s.length - m;
    let sum = 0;
    let mn = s[start];
    let mx = s[start];
    for (let k = start; k < s.length; k++) {
      sum += s[k];
      if (s[k] < mn) {
        mn = s[k];
      }
      if (s[k] > mx) {
        mx = s[k];
      }
    }
    const mean = sum / m;
    let vs = 0;
    for (let k = start; k < s.length; k++) {
      const d = s[k] - mean;
      vs += d * d;
    }
    const std = Math.sqrt(vs / m);
    const cur = s[s.length - 1];
    return meta.label + ' 当前 ' + cur.toFixed(2) + ' · 均值 ' + mean.toFixed(2)
      + ' · σ ' + std.toFixed(2) + ' · [' + mn.toFixed(2) + ', ' + mx.toFixed(2) + '] '
      + meta.unit;
  }

  private startNativeView(): void {
    if (!this.ready || this.pageIdx !== 0 || !this.useNative || this.viewMode === 'map') {
      return;
    }
    const ctx = this.gridCtx;
    const W = ctx.width;
    const H = ctx.height;
    if (W <= 0 || H <= 0) {
      return;
    }
    if (this.nativeBusy) {
      this.nativePending = true;
      return;
    }
    const w = Math.floor(W);
    const h = Math.floor(H);
    const mode = this.viewMode;
    const meta = FIELD_META[this.fieldIdx];
    let mn = 0;
    let mx = 0;
    let any = false;
    if (mode === 'field') {
      const vals = this.gridVals[this.fieldIdx];
      const has = this.gridHas[this.fieldIdx];
      for (let i = 0; i < CELLS; i++) {
        if (has[i]) {
          const v = vals[i];
          if (!any) {
            mn = v;
            mx = v;
            any = true;
          } else {
            if (v < mn) {
              mn = v;
            }
            if (v > mx) {
              mx = v;
            }
          }
        }
      }
      if (!any) {
        this.drawNoData(ctx, W, H);
        return;
      }
      const hasNum: number[] = [];
      for (let i = 0; i < CELLS; i++) {
        hasNum.push(has[i] ? 1 : 0);
      }
      this.nativeBusy = true;
      this.nativePending = false;
      const t0 = Date.now();
      const buf: ArrayBuffer = entry.renderField(vals, hasNum, w, h, this.camYaw, this.camPitch);
      this.afterNativeRender(ctx, buf, mode, meta, mn, mx, h, Date.now() - t0, t0, w, h);
      return;
    }
    if (mode === 'volume') {
      let topIdx = this.fieldIdx;
      let botIdx = this.fieldIdx;
      if (this.fieldIdx === 0) {
        topIdx = 0;
        botIdx = 2;
      } else if (this.fieldIdx === 2) {
        topIdx = 2;
        botIdx = 2;
      }
      const topVals = this.gridVals[topIdx];
      const topHas = this.gridHas[topIdx];
      const botVals = this.gridVals[botIdx];
      const botHas = this.gridHas[botIdx];
      for (let pass = 0; pass < 2; pass++) {
        const vv = pass === 0 ? topVals : botVals;
        const hh = pass === 0 ? topHas : botHas;
        for (let i = 0; i < CELLS; i++) {
          if (hh[i]) {
            const v = vv[i];
            if (!any) {
              mn = v;
              mx = v;
              any = true;
            } else {
              if (v < mn) {
                mn = v;
              }
              if (v > mx) {
                mx = v;
              }
            }
          }
        }
      }
      if (!any) {
        this.drawNoData(ctx, W, H);
        return;
      }
      const topN: number[] = [];
      const topHN: number[] = [];
      const botN: number[] = [];
      const botHN: number[] = [];
      for (let i = 0; i < CELLS; i++) {
        topN.push(topVals[i]);
        topHN.push(topHas[i] ? 1 : 0);
        botN.push(botVals[i]);
        botHN.push(botHas[i] ? 1 : 0);
      }
      this.nativeBusy = true;
      this.nativePending = false;
      const t0 = Date.now();
      const rw = Math.max(1, Math.floor(w / 2));
      const rh = Math.max(1, Math.floor(h / 2));
      const buf: ArrayBuffer = entry.renderVolume(topN, topHN, botN, botHN, rw, rh,
        this.camYaw, this.camPitch);
      this.afterNativeRender(ctx, buf, mode, meta, mn, mx, h, Date.now() - t0, t0, rw, rh);
      return;
    }
    if (mode === 'multi') {
      const allVals: number[] = [];
      const allHas: number[] = [];
      for (let f = 0; f < FIELD_META.length; f++) {
        for (let i = 0; i < CELLS; i++) {
          allVals.push(this.gridVals[f][i]);
          allHas.push(this.gridHas[f][i] ? 1 : 0);
        }
      }
      this.nativeBusy = true;
      this.nativePending = false;
      const t0 = Date.now();
      const buf: ArrayBuffer = entry.renderMulti(allVals, allHas, w, h, this.camYaw, this.camPitch, this.fieldIdx);
      this.afterNativeRender(ctx, buf, mode, meta, 0, 1, h, Date.now() - t0, t0, w, h);
    }
  }

  private drawNoData(ctx: CanvasRenderingContext2D, W: number, H: number): void {
    ctx.clearRect(0, 0, W, H);
    ctx.fillStyle = '#161b22';
    ctx.fillRect(0, 0, W, H);
    ctx.fillStyle = '#3a4553';
    ctx.font = '14px sans-serif';
    ctx.fillText('该场暂无数据（等待采集帧或传感器未接入）', W / 2 - 120, H / 2);
  }

  private afterNativeRender(ctx: CanvasRenderingContext2D, buf: ArrayBuffer, mode: string,
                            meta: FieldMeta, mn: number, mx: number, H: number,
                            dtNative: number, t0: number, bw: number, bh: number): void {
    const cw = Math.floor(this.gridCtx.width);
    const ch = Math.floor(this.gridCtx.height);
    const opts: image.InitializationOptions = {
      size: { width: bw, height: bh },
      pixelFormat: image.PixelMapFormat.RGBA_8888,
      editable: false
    };
    image.createPixelMap(buf, opts).then((pm: image.PixelMap) => {
      try {
        ctx.drawImage(pm, 0, 0, cw, ch);
        if (mode === 'multi') {
          this.drawMultiOverlay(ctx, cw, ch);
        } else {
          this.drawNativeBar(ctx, meta, mn, mx, H, mode === 'volume');
        }
      } catch (e) {
        hilog.error(0x0000, LOG_TAG, 'native draw failed');
      }
      pm.release();
      this.nativeBusy = false;
      if (this.frames % 10 === 0) {
        hilog.info(0x0000, LOG_TAG, 'native ms mode=%{public}s render=%{public}d total=%{public}d',
          mode, dtNative, Date.now() - t0);
      }
      if (this.nativePending) {
        this.startNativeView();
      }
    }).catch((err: BusinessError) => {
      this.nativeBusy = false;
      hilog.error(0x0000, LOG_TAG, 'native pixelmap failed code=%{public}d', err.code);
    });
  }

  private drawNativeBar(ctx: CanvasRenderingContext2D, meta: FieldMeta, mn: number,
                        mx: number, H: number, isVolume: boolean): void {
    const spanN = mx - mn;
    const barX = 12;
    const barW = 12;
    const barH = isVolume ? H * 0.46 : H * 0.5;
    const barY = isVolume ? H * 0.26 : H * 0.24;
    for (let i = 0; i < barH; i++) {
      const t5 = 1 - i / barH;
      ctx.fillStyle = heatColor(mn + spanN * t5, mn, mx);
      ctx.fillRect(barX, barY + i, barW, 1);
    }
    ctx.strokeStyle = '#3a4553';
    ctx.strokeRect(barX, barY, barW, barH);
    ctx.fillStyle = '#c9d5e5';
    ctx.font = '11px sans-serif';
    ctx.fillText(mx.toFixed(2) + ' ' + meta.unit, barX + barW + 6, barY + 12);
    ctx.fillText(mn.toFixed(2) + ' ' + meta.unit, barX + barW + 6, barY + barH);
    ctx.fillStyle = '#6e7b8c';
    let label = meta.label + ' · C++ 渲染 · 帧 ' + this.frames;
    if (isVolume) {
      label = meta.label + ' · C++ · 10×10×5 切片叠合';
    }
    ctx.fillText(label, barX + barW + 6, barY - 8);
  }

  private drawMultiOverlay(ctx: CanvasRenderingContext2D, W: number, H: number): void {
    const cols = 4;
    const rows = 2;
    const pad = 8;
    const cw = (W - pad * (cols + 1)) / cols;
    const ch = (H - pad * (rows + 1)) / rows;
    ctx.font = '11px sans-serif';
    for (let f = 0; f < FIELD_META.length; f++) {
      const col = f % cols;
      const row = Math.floor(f / cols);
      const x0 = pad + col * (cw + pad);
      const y0 = pad + row * (ch + pad);
      const meta = FIELD_META[f];
      let any2 = false;
      let fmn = 0;
      let fmx = 0;
      for (let i = 0; i < CELLS; i++) {
        if (this.gridHas[f][i]) {
          const v = this.gridVals[f][i];
          if (!any2) {
            fmn = v;
            fmx = v;
            any2 = true;
          } else {
            if (v < fmn) {
              fmn = v;
            }
            if (v > fmx) {
              fmx = v;
            }
          }
        }
      }
      ctx.fillStyle = '#9db4d0';
      if (!any2) {
        ctx.fillText(meta.label + '  无数据', x0 + 8, y0 + 16);
      } else {
        ctx.fillText(meta.label + '  ' + fmn.toFixed(1) + '~' + fmx.toFixed(1) + ' ' + meta.unit,
          x0 + 8, y0 + 16);
      }
    }
  }

  // ---------------- 绘图：平面场 ----------------

  private drawGrid(): void {
    const ctx = this.gridCtx;
    const W = ctx.width;
    const H = ctx.height;
    if (W <= 0 || H <= 0) {
      return;
    }
    if (this.useNative && this.viewMode !== 'map') {
      this.startNativeView();
      return;
    }
    ctx.clearRect(0, 0, W, H);
    ctx.fillStyle = '#161b22';
    ctx.fillRect(0, 0, W, H);
    if (this.viewMode === 'multi') {
      this.drawMulti(ctx, W, H);
      return;
    }
    if (this.viewMode === 'volume') {
      this.drawVolume3D(ctx, W, H);
      return;
    }
    this.drawField(ctx, W, H);
  }

  private drawField(ctx: CanvasRenderingContext2D, W: number, H: number): void {
    const meta = FIELD_META[this.fieldIdx];
    const field = buildDense(GRID_N, GRID_N,
      this.gridVals[this.fieldIdx], this.gridHas[this.fieldIdx], DENSE_N);
    if (!field.any) {
      ctx.fillStyle = '#3a4553';
      ctx.font = '14px sans-serif';
      ctx.fillText('该场暂无数据（等待采集帧或传感器未接入）', W / 2 - 120, H / 2);
      return;
    }

    const rows = GRID_N;
    const cols = GRID_N;
    const n = field.n;
    const span = field.max - field.min;
    const yScale = span > 1e-9 ? 1.4 / span : 0;
    const cam = new OrbitCam();
    cam.yaw = this.camYaw;
    cam.pitch = this.camPitch;
    cam.dist = 6.6;
    cam.focal = (H * 0.5) / Math.tan(20 * Math.PI / 180);
    cam.cx = W / 2;
    cam.cy = H * 0.52;
    cam.focusY = 0.55;
    const proj = (gx: number, gz: number, v: number): ScreenPoint => {
      return cam.project(gx - (GRID_N - 1) / 2, (v - field.min) * yScale, gz - (GRID_N - 1) / 2);
    };

    const quads: QuadData[] = [];
    for (let j = 0; j < n - 1; j++) {
      for (let i = 0; i < n - 1; i++) {
        const v00 = field.vals[j * n + i];
        const v10 = field.vals[j * n + i + 1];
        const v11 = field.vals[(j + 1) * n + i + 1];
        const v01 = field.vals[(j + 1) * n + i];
        const avg = (v00 + v10 + v11 + v01) / 4;
        const gx0 = (cols - 1) * i / (n - 1);
        const gx1 = (cols - 1) * (i + 1) / (n - 1);
        const gz0 = (rows - 1) * j / (n - 1);
        const gz1 = (rows - 1) * (j + 1) / (n - 1);
        const p00 = proj(gx0, gz0, v00);
        const p10 = proj(gx1, gz0, v10);
        const p11 = proj(gx1, gz1, v11);
        const p01 = proj(gx0, gz1, v01);
        const q = new QuadData();
        q.avg = avg;
        q.depth = (p00.depth + p10.depth + p11.depth + p01.depth) / 4;
        q.x0 = p00.x; q.y0 = p00.y;
        q.x1 = p10.x; q.y1 = p10.y;
        q.x2 = p11.x; q.y2 = p11.y;
        q.x3 = p01.x; q.y3 = p01.y;
        // 光照：由高度差求法线，与光方向点乘
        const dxg = gx1 - gx0;
        const dzg = gz1 - gz0;
        const dyx = (v10 - v00) * yScale;
        const dyz = (v01 - v00) * yScale;
        let nx = dyx * dzg;
        let ny = -dxg * dzg;
        let nz = dxg * dyz;
        const len = Math.sqrt(nx * nx + ny * ny + nz * nz);
        let diffuse = 0.6;
        if (len > 1e-9) {
          nx /= len;
          ny /= len;
          nz /= len;
          diffuse = nx * (-0.4) + ny * 0.8 + nz * (-0.45);
          if (diffuse < 0) {
            diffuse = 0;
          }
        }
        let bright = 0.55 + 0.45 * diffuse;
        // 轻微雾化：越远越暗
        let fogT = (q.depth - 5.0) / 5.0;
        fogT = fogT < 0 ? 0 : (fogT > 1 ? 1 : fogT);
        bright *= (1 - 0.15 * fogT);
        q.shade = bright;
        quads.push(q);
      }
    }
    // 地面网格（三视图都画，提供深度参照）
    ctx.strokeStyle = 'rgba(160,180,210,0.22)';
    ctx.lineWidth = 1;
    for (let gi = 0; gi < GRID_N; gi++) {
      const a1 = proj(gi, 0, field.min);
      const b1 = proj(gi, GRID_N - 1, field.min);
      ctx.beginPath();
      ctx.moveTo(a1.x, a1.y);
      ctx.lineTo(b1.x, b1.y);
      ctx.stroke();
      const a2 = proj(0, gi, field.min);
      const b2 = proj(GRID_N - 1, gi, field.min);
      ctx.beginPath();
      ctx.moveTo(a2.x, a2.y);
      ctx.lineTo(b2.x, b2.y);
      ctx.stroke();
    }

    // 透视下远处先画
    quads.sort((a: QuadData, b: QuadData): number => b.depth - a.depth);
    // 每个面片略微外扩 1.5%，盖住相邻面片之间的抗锯齿缝
    const grow = 1.015;
    for (let k = 0; k < quads.length; k++) {
      const q = quads[k];
      const col = heatShaded(q.avg, field.min, field.max, q.shade);
      const mx = (q.x0 + q.x1 + q.x2 + q.x3) / 4;
      const my = (q.y0 + q.y1 + q.y2 + q.y3) / 4;
      ctx.beginPath();
      ctx.moveTo(mx + (q.x0 - mx) * grow, my + (q.y0 - my) * grow);
      ctx.lineTo(mx + (q.x1 - mx) * grow, my + (q.y1 - my) * grow);
      ctx.lineTo(mx + (q.x2 - mx) * grow, my + (q.y2 - my) * grow);
      ctx.lineTo(mx + (q.x3 - mx) * grow, my + (q.y3 - my) * grow);
      ctx.closePath();
      ctx.fillStyle = col;
      ctx.fill();
    }

    // 等值线
    const nLines = CONTOUR_LINES;
    if (span > 1e-9) {
      ctx.strokeStyle = 'rgba(255,255,255,0.5)';
      ctx.lineWidth = 0.8;
      for (let li = 1; li <= nLines; li++) {
        const level = field.min + span * li / (nLines + 1);
        ctx.beginPath();
        for (let j = 0; j < n - 1; j++) {
          for (let i = 0; i < n - 1; i++) {
            const a = field.vals[j * n + i];
            const b = field.vals[j * n + i + 1];
            const c2 = field.vals[(j + 1) * n + i + 1];
            const d = field.vals[(j + 1) * n + i];
            const idx = (a > level ? 1 : 0) | (b > level ? 2 : 0)
              | (c2 > level ? 4 : 0) | (d > level ? 8 : 0);
            if (idx === 0 || idx === 15) {
              continue;
            }
            const gx0 = (cols - 1) * i / (n - 1);
            const gx1 = (cols - 1) * (i + 1) / (n - 1);
            const gz0 = (rows - 1) * j / (n - 1);
            const gz1 = (rows - 1) * (j + 1) / (n - 1);
            const pts: ScreenPoint[] = [];
            if ((a > level) !== (b > level)) {
              const t1 = (level - a) / ((b - a) || 1e-9);
              pts.push(proj(gx0 + (gx1 - gx0) * t1, gz0, level));
            }
            if ((b > level) !== (c2 > level)) {
              const t2 = (level - b) / ((c2 - b) || 1e-9);
              pts.push(proj(gx1, gz0 + (gz1 - gz0) * t2, level));
            }
            if ((c2 > level) !== (d > level)) {
              const t3 = (level - c2) / ((d - c2) || 1e-9);
              pts.push(proj(gx1 + (gx0 - gx1) * t3, gz1, level));
            }
            if ((d > level) !== (a > level)) {
              const t4 = (level - d) / ((a - d) || 1e-9);
              pts.push(proj(gx0, gz1 + (gz0 - gz1) * t4, level));
            }
            if (pts.length >= 2) {
              ctx.moveTo(pts[0].x, pts[0].y);
              ctx.lineTo(pts[1].x, pts[1].y);
            }
          }
        }
        ctx.stroke();
      }
    }

    if (this.viewMode === 'map') {
      // 采样轨迹 + 采样点
      if (this.trail.length >= 1) {
        if (this.trail.length >= 2) {
          ctx.strokeStyle = 'rgba(0,255,255,0.85)';
          ctx.lineWidth = 2;
          ctx.beginPath();
          for (let ti = 0; ti < this.trail.length; ti++) {
            const cIdx = this.trail[ti];
            const tgx = cIdx % GRID_N;
            const tgz = Math.floor(cIdx / GRID_N);
            const tvi = Math.round(tgx / (cols - 1) * (n - 1));
            const tvj = Math.round(tgz / (rows - 1) * (n - 1));
            const tv = field.vals[tvj * n + tvi];
            const tp = proj(tgx, tgz, tv);
            if (ti === 0) {
              ctx.moveTo(tp.x, tp.y);
            } else {
              ctx.lineTo(tp.x, tp.y);
            }
          }
          ctx.stroke();
        }
        ctx.fillStyle = 'rgba(0,255,255,0.9)';
        for (let ti = 0; ti < this.trail.length; ti++) {
          const cIdx = this.trail[ti];
          const tgx = cIdx % GRID_N;
          const tgz = Math.floor(cIdx / GRID_N);
          const tvi = Math.round(tgx / (cols - 1) * (n - 1));
          const tvj = Math.round(tgz / (rows - 1) * (n - 1));
          const tv = field.vals[tvj * n + tvi];
          const tp = proj(tgx, tgz, tv);
          ctx.beginPath();
          ctx.arc(tp.x, tp.y, 2.5, 0, 6.2832);
          ctx.fill();
        }
        // 小车当前位置标记
        const lastIdx = this.trail[this.trail.length - 1];
        const lgx = lastIdx % GRID_N;
        const lgz = Math.floor(lastIdx / GRID_N);
        const lvi = Math.round(lgx / (cols - 1) * (n - 1));
        const lvj = Math.round(lgz / (rows - 1) * (n - 1));
        const lv = field.vals[lvj * n + lvi];
        const top = proj(lgx, lgz, lv);
        const base = proj(lgx, lgz, field.min);
        ctx.strokeStyle = '#ff4d4f';
        ctx.lineWidth = 2;
        ctx.beginPath();
        ctx.moveTo(base.x, base.y);
        ctx.lineTo(top.x, top.y);
        ctx.stroke();
        ctx.fillStyle = '#ff4d4f';
        ctx.beginPath();
        ctx.arc(top.x, top.y, 6, 0, 6.2832);
        ctx.fill();
        ctx.fillStyle = '#ffffff';
        ctx.font = '12px sans-serif';
        ctx.fillText('小车', top.x + 9, top.y - 6);
      }
    }

    // 色标
    const barX = 12;
    const barW = 12;
    const barH = H * 0.5;
    const barY = H * 0.24;
    for (let i = 0; i < barH; i++) {
      const t5 = 1 - i / barH;
      const v5 = field.min + span * t5;
      ctx.fillStyle = heatColor(v5, field.min, field.max);
      ctx.fillRect(barX, barY + i, barW, 1);
    }
    ctx.strokeStyle = '#3a4553';
    ctx.strokeRect(barX, barY, barW, barH);
    ctx.fillStyle = '#c9d5e5';
    ctx.font = '11px sans-serif';
    ctx.fillText(field.max.toFixed(2) + ' ' + meta.unit, barX + barW + 6, barY + 12);
    ctx.fillText(field.min.toFixed(2) + ' ' + meta.unit, barX + barW + 6, barY + barH);
    ctx.fillStyle = '#6e7b8c';
    ctx.fillText(meta.label + ' · 帧 ' + this.frames + ' · 等值线 ' + nLines,
      barX + barW + 6, barY - 8);

  }

  // ---------------- 绘图：多场同屏 ----------------

  private drawMulti(ctx: CanvasRenderingContext2D, W: number, H: number): void {
    const cols = 4;
    const rows = 2;
    const pad = 8;
    const n = 12;
    const cw = (W - pad * (cols + 1)) / cols;
    const ch = (H - pad * (rows + 1)) / rows;
    for (let f = 0; f < FIELD_META.length; f++) {
      const col = f % cols;
      const row = Math.floor(f / cols);
      const x0 = pad + col * (cw + pad);
      const y0 = pad + row * (ch + pad);
      const meta = FIELD_META[f];
      const field = buildDense(GRID_N, GRID_N, this.gridVals[f], this.gridHas[f], n);
      // 面板底 + 边框
      ctx.fillStyle = '#0e1116';
      ctx.fillRect(x0, y0, cw, ch);
      ctx.strokeStyle = f === this.fieldIdx ? '#2f6df6' : '#1b2330';
      ctx.lineWidth = f === this.fieldIdx ? 2 : 1;
      ctx.strokeRect(x0 + 1, y0 + 1, cw - 2, ch - 2);
      ctx.fillStyle = '#9db4d0';
      ctx.font = '11px sans-serif';
      if (!field.any) {
        ctx.fillText(meta.label + '  无数据', x0 + 8, y0 + 16);
        continue;
      }
      ctx.fillText(meta.label + '  ' + field.min.toFixed(1) + '~' + field.max.toFixed(1) + ' '
        + meta.unit, x0 + 8, y0 + 16);

      // 小三维模型：透视相机（每个面板独立相机中心，共用全局旋转角）
      const cam = new OrbitCam();
      cam.yaw = this.camYaw;
      cam.pitch = this.camPitch;
      cam.dist = 6.8;
      cam.focal = Math.min(cw * 0.75, ch * 1.15);
      cam.cx = x0 + cw / 2;
      cam.cy = y0 + ch * 0.58;
      cam.focusY = 0.55;
      const span = field.max - field.min;
      const yScale = span > 1e-9 ? 1.4 / span : 0;
      const proj = (gx: number, gz: number, v: number): ScreenPoint => {
        return cam.project(gx - (GRID_N - 1) / 2, (v - field.min) * yScale, gz - (GRID_N - 1) / 2);
      };
      const quads: QuadData[] = [];
      for (let j = 0; j < n - 1; j++) {
        for (let i = 0; i < n - 1; i++) {
          const v00 = field.vals[j * n + i];
          const v10 = field.vals[j * n + i + 1];
          const v11 = field.vals[(j + 1) * n + i + 1];
          const v01 = field.vals[(j + 1) * n + i];
          const avg = (v00 + v10 + v11 + v01) / 4;
          const gx0 = (GRID_N - 1) * i / (n - 1);
          const gx1 = (GRID_N - 1) * (i + 1) / (n - 1);
          const gz0 = (GRID_N - 1) * j / (n - 1);
          const gz1 = (GRID_N - 1) * (j + 1) / (n - 1);
          const p00 = proj(gx0, gz0, v00);
          const p10 = proj(gx1, gz0, v10);
          const p11 = proj(gx1, gz1, v11);
          const p01 = proj(gx0, gz1, v01);
          const q = new QuadData();
          q.avg = avg;
          q.depth = (p00.depth + p10.depth + p11.depth + p01.depth) / 4;
          q.x0 = p00.x; q.y0 = p00.y;
          q.x1 = p10.x; q.y1 = p10.y;
          q.x2 = p11.x; q.y2 = p11.y;
          q.x3 = p01.x; q.y3 = p01.y;
          // 光照
          const dxg = gx1 - gx0;
          const dzg = gz1 - gz0;
          const dyx = (v10 - v00) * yScale;
          const dyz = (v01 - v00) * yScale;
          let nx = dyx * dzg;
          let ny = -dxg * dzg;
          let nz = dxg * dyz;
          const len = Math.sqrt(nx * nx + ny * ny + nz * nz);
          let diffuse = 0.6;
          if (len > 1e-9) {
            nx /= len;
            ny /= len;
            nz /= len;
            diffuse = nx * (-0.4) + ny * 0.8 + nz * (-0.45);
            if (diffuse < 0) {
              diffuse = 0;
            }
          }
          q.shade = 0.55 + 0.45 * diffuse;
          quads.push(q);
        }
      }
      quads.sort((a: QuadData, b: QuadData): number => b.depth - a.depth);
      const growM = 1.015;
      for (let k = 0; k < quads.length; k++) {
        const q = quads[k];
        const colr = heatShaded(q.avg, field.min, field.max, q.shade);
        const mx = (q.x0 + q.x1 + q.x2 + q.x3) / 4;
        const my = (q.y0 + q.y1 + q.y2 + q.y3) / 4;
        ctx.beginPath();
        ctx.moveTo(mx + (q.x0 - mx) * growM, my + (q.y0 - my) * growM);
        ctx.lineTo(mx + (q.x1 - mx) * growM, my + (q.y1 - my) * growM);
        ctx.lineTo(mx + (q.x2 - mx) * growM, my + (q.y2 - my) * growM);
        ctx.lineTo(mx + (q.x3 - mx) * growM, my + (q.y3 - my) * growM);
        ctx.closePath();
        ctx.fillStyle = colr;
        ctx.fill();
      }
    }
  }

  // ---------------- 绘图：三维切片 ----------------

  private drawVolume3D(ctx: CanvasRenderingContext2D, W: number, H: number): void {
    const meta = FIELD_META[this.fieldIdx];
    const nx = 12;
    const ny = 12;
    const nz = 5;
    const fa = buildDense(GRID_N, GRID_N, this.gridVals[0], this.gridHas[0], nx);
    const fs = buildDense(GRID_N, GRID_N, this.gridVals[2], this.gridHas[2], nx);
    let vol: VolumeData;
    if (this.fieldIdx === 0) {
      vol = buildVolume(fa, fs, nz);
    } else if (this.fieldIdx === 2) {
      vol = buildVolume(fs, fs, nz);
    } else {
      const fd = buildDense(GRID_N, GRID_N,
        this.gridVals[this.fieldIdx], this.gridHas[this.fieldIdx], nx);
      vol = buildVolume(fd, fd, nz);
    }
    if (!vol.any) {
      ctx.fillStyle = '#3a4553';
      ctx.font = '14px sans-serif';
      ctx.fillText('该场暂无数据', W / 2 - 50, H / 2);
      return;
    }

    const cam = new OrbitCam();
    cam.yaw = this.camYaw;
    cam.pitch = this.camPitch;
    cam.dist = 6.8;
    cam.focal = (H * 0.5) / Math.tan(20 * Math.PI / 180);
    cam.cx = W / 2;
    cam.cy = H * 0.50;
    cam.focusY = 0.7;

    const proj = (x: number, y: number, z: number): ScreenPoint => {
      return cam.project(x * 2, y * 1.4, z * 2);
    };

    // 线框
    const corners: number[][] = [
      [-1, 0, -1], [1, 0, -1], [1, 0, 1], [-1, 0, 1],
      [-1, 1, -1], [1, 1, -1], [1, 1, 1], [-1, 1, 1]
    ];
    const cp: ScreenPoint[] = [];
    for (let i = 0; i < corners.length; i++) {
      cp.push(proj(corners[i][0], corners[i][1], corners[i][2]));
    }
    const edges: number[][] = [
      [0, 1], [1, 2], [2, 3], [3, 0],
      [4, 5], [5, 6], [6, 7], [7, 4],
      [0, 4], [1, 5], [2, 6], [3, 7]
    ];
    ctx.strokeStyle = 'rgba(160,180,210,0.5)';
    ctx.lineWidth = 1;
    for (let i = 0; i < edges.length; i++) {
      const a = cp[edges[i][0]];
      const b = cp[edges[i][1]];
      ctx.beginPath();
      ctx.moveTo(a.x, a.y);
      ctx.lineTo(b.x, b.y);
      ctx.stroke();
    }

    // 切片（透视：按深度从远到近画）
    const span = vol.max - vol.min;
    const quads: QuadData[] = [];
    for (let k = 0; k < nz; k++) {
      const y = nz > 1 ? k / (nz - 1) : 0.5;
      for (let j = 0; j < ny - 1; j++) {
        for (let i = 0; i < nx - 1; i++) {
          const idx0 = (k * ny + j) * nx + i;
          const v00 = vol.data[idx0];
          const v10 = vol.data[idx0 + 1];
          const v11 = vol.data[idx0 + nx + 1];
          const v01 = vol.data[idx0 + nx];
          const avg = (v00 + v10 + v11 + v01) / 4;
          const gx0 = i / (nx - 1) * 2 - 1;
          const gx1 = (i + 1) / (nx - 1) * 2 - 1;
          const gz0 = j / (ny - 1) * 2 - 1;
          const gz1 = (j + 1) / (ny - 1) * 2 - 1;
          const p00 = proj(gx0, y, gz0);
          const p10 = proj(gx1, y, gz0);
          const p11 = proj(gx1, y, gz1);
          const p01 = proj(gx0, y, gz1);
          const q = new QuadData();
          q.avg = avg;
          q.depth = (p00.depth + p10.depth + p11.depth + p01.depth) / 4;
          q.x0 = p00.x; q.y0 = p00.y;
          q.x1 = p10.x; q.y1 = p10.y;
          q.x2 = p11.x; q.y2 = p11.y;
          q.x3 = p01.x; q.y3 = p01.y;
          quads.push(q);
        }
      }
    }
    quads.sort((a: QuadData, b: QuadData): number => b.depth - a.depth);
    for (let kq = 0; kq < quads.length; kq++) {
      const q = quads[kq];
      const t = span > 1e-9 ? (q.avg - vol.min) / span : 0.5;
      ctx.beginPath();
      ctx.moveTo(q.x0, q.y0);
      ctx.lineTo(q.x1, q.y1);
      ctx.lineTo(q.x2, q.y2);
      ctx.lineTo(q.x3, q.y3);
      ctx.closePath();
      ctx.fillStyle = heatRgba(t, 0.72);
      ctx.fill();
    }

    // 色标
    const barX = 12;
    const barW = 12;
    const barH = H * 0.46;
    const barY = H * 0.26;
    for (let i = 0; i < barH; i++) {
      const t2 = 1 - i / barH;
      ctx.fillStyle = heatColor(vol.min + span * t2, vol.min, vol.max);
      ctx.fillRect(barX, barY + i, barW, 1);
    }
    ctx.strokeStyle = '#3a4553';
    ctx.strokeRect(barX, barY, barW, barH);
    ctx.fillStyle = '#c9d5e5';
    ctx.font = '11px sans-serif';
    ctx.fillText(vol.max.toFixed(2) + ' ' + meta.unit, barX + barW + 6, barY + 12);
    ctx.fillText(vol.min.toFixed(2) + ' ' + meta.unit, barX + barW + 6, barY + barH);
    ctx.fillStyle = '#6e7b8c';
    ctx.fillText(meta.label + ' · ' + nx + '×' + ny + '×' + nz + ' 切片叠合',
      barX + barW + 6, barY - 8);
  }

  // ---------------- 绘图：趋势图 ----------------

  private drawChart(): void {
    const ctx = this.chartCtx;
    const W = ctx.width;
    const H = ctx.height;
    if (W <= 0 || H <= 0) {
      return;
    }
    ctx.clearRect(0, 0, W, H);
    ctx.fillStyle = '#161b22';
    ctx.fillRect(0, 0, W, H);

    const s = this.series[this.fieldIdx];
    if (s.length < 2) {
      ctx.fillStyle = '#3a4553';
      ctx.font = '12px sans-serif';
      ctx.fillText('等待数据…', W / 2 - 30, H / 2);
      return;
    }
    const fc = forecastLinear(s, FORECAST_STEPS);
    const all: number[] = [];
    for (let i = 0; i < s.length; i++) {
      all.push(s[i]);
    }
    for (let i = 0; i < fc.length; i++) {
      all.push(fc[i]);
    }
    let mn = all[0];
    let mx = all[0];
    for (let i = 1; i < all.length; i++) {
      if (all[i] < mn) {
        mn = all[i];
      }
      if (all[i] > mx) {
        mx = all[i];
      }
    }
    if (mx - mn < 0.5) {
      mx += 0.5;
      mn -= 0.5;
    }

    const pad = 30;
    const total = all.length;
    const xOf = (i: number): number => pad + (W - pad * 2) * i / (total - 1);
    const yOf = (v: number): number => H - pad - (H - pad * 2) * (v - mn) / (mx - mn);

    ctx.strokeStyle = '#2a3340';
    ctx.lineWidth = 1;
    for (let k = 0; k <= 3; k++) {
      const y = pad + (H - pad * 2) * k / 3;
      ctx.beginPath();
      ctx.moveTo(pad, y);
      ctx.lineTo(W - pad, y);
      ctx.stroke();
    }

    ctx.fillStyle = '#6e7b8c';
    ctx.font = '10px sans-serif';
    ctx.fillText(mn.toFixed(1), 4, H - pad);
    ctx.fillText(mx.toFixed(1), 4, pad + 4);

    ctx.strokeStyle = '#4da3ff';
    ctx.lineWidth = 2;
    ctx.beginPath();
    for (let i = 0; i < s.length; i++) {
      if (i === 0) {
        ctx.moveTo(xOf(i), yOf(s[i]));
      } else {
        ctx.lineTo(xOf(i), yOf(s[i]));
      }
    }
    ctx.stroke();

    if (fc.length > 0) {
      ctx.strokeStyle = '#ffb454';
      ctx.setLineDash([5, 4]);
      ctx.beginPath();
      ctx.moveTo(xOf(s.length - 1), yOf(s[s.length - 1]));
      for (let i = 0; i < fc.length; i++) {
        ctx.lineTo(xOf(s.length + i), yOf(fc[i]));
      }
      ctx.stroke();
      ctx.setLineDash([]);
    }
  }

  // ---------------- 页面 ----------------

  private pageTitle(): string {
    if (this.pageIdx === 0) {
      return '模型 · 三维环境感知';
    }
    if (this.pageIdx === 1) {
      return '小车控制 · 地图';
    }
    return '端侧 AI 分析';
  }

  @Builder
  modelPage() {
    Column() {
      Scroll() {
        Row({ space: 6 }) {
          ForEach(FIELD_META, (m: FieldMeta, i: number) => {
            Text(m.label)
              .fontSize(12)
              .fontColor(i === this.fieldIdx ? '#ffffff' : '#9db4d0')
              .backgroundColor(i === this.fieldIdx ? '#2f6df6' : '#1c2330')
              .padding({ left: 9, right: 9, top: 5, bottom: 5 })
              .borderRadius(12)
              .onClick(() => {
                this.fieldIdx = i;
                this.redraw();
              })
          }, (m: FieldMeta) => m.key)
        }
        .padding({ left: 14, right: 14, top: 4, bottom: 4 })
      }
      .scrollable(ScrollDirection.Horizontal)
      .scrollBar(BarState.Off)
      .width('100%')

      Row({ space: 6 }) {
        Button('平面场')
          .fontSize(12)
          .height(28)
          .backgroundColor(this.viewMode === 'field' ? '#2f6df6' : '#1c2330')
          .onClick(() => {
            this.viewMode = 'field';
            this.redraw();
          })
        Button('3D 切片')
          .fontSize(12)
          .height(28)
          .backgroundColor(this.viewMode === 'volume' ? '#2f6df6' : '#1c2330')
          .onClick(() => {
            this.viewMode = 'volume';
            this.redraw();
          })
        Button('多场同屏')
          .fontSize(12)
          .height(28)
          .backgroundColor(this.viewMode === 'multi' ? '#2f6df6' : '#1c2330')
          .onClick(() => {
            this.viewMode = 'multi';
            this.redraw();
          })
        Button('3D 地图')
          .fontSize(12)
          .height(28)
          .backgroundColor(this.viewMode === 'map' ? '#2f6df6' : '#1c2330')
          .onClick(() => {
            this.viewMode = 'map';
            this.redraw();
          })
        Text('拖动旋转')
          .fontSize(11)
          .fontColor('#6e7b8c')
        Text(this.useNative ? '渲染:C++' : '渲染:ArkTS')
          .fontSize(11)
          .fontColor(this.useNative ? '#4da3ff' : '#9db4d0')
          .padding({ left: 8, right: 8, top: 4, bottom: 4 })
          .backgroundColor('#1c2330')
          .borderRadius(10)
          .onClick(() => {
            this.useNative = !this.useNative;
            this.redraw();
          })
        Blank()
        Toggle({ type: ToggleType.Switch, isOn: this.simOn })
          .onChange((isOn: boolean) => {
            this.simOn = isOn;
            this.resetKnn();
          })
        Text('模拟')
          .fontSize(11)
          .fontColor('#9db4d0')
      }
      .width('100%')
      .padding({ left: 14, right: 14, top: 2, bottom: 2 })

      Canvas(this.gridCtx)
        .width('100%')
        .layoutWeight(5)
        .onReady(() => {
          this.ready = true;
          hilog.info(0x0000, LOG_TAG, 'canvas ready w=%{public}d h=%{public}d',
            this.gridCtx.width, this.gridCtx.height);
          this.redraw();
        })
        .onTouch((event: TouchEvent) => {
          if (event.touches.length > 0) {
            const t = event.touches[0];
            if (event.type === TouchType.Down) {
              this.dragX = t.x;
              this.dragY = t.y;
            } else if (event.type === TouchType.Move) {
              const dx = t.x - this.dragX;
              const dy = t.y - this.dragY;
              this.dragX = t.x;
              this.dragY = t.y;
              this.camYaw += dx * 0.01;
              this.camPitch -= dy * 0.01;
              if (this.camPitch < 0.30) {
                this.camPitch = 0.30;
              }
              if (this.camPitch > 1.40) {
                this.camPitch = 1.40;
              }
              if (this.useNative && this.viewMode !== 'map') {
                this.startNativeView();
              } else {
                this.redraw();
              }
            }
          }
        })

      if (this.viewMode !== 'multi') {
        Text(this.chartTitle)
          .fontSize(10)
          .fontColor('#6e7b8c')
          .width('100%')
          .padding({ left: 14 })

        Canvas(this.chartCtx)
          .width('100%')
          .layoutWeight(2)
          .onReady(() => {
            this.redraw();
          })

        Row({ space: 22 }) {
          Column() {
            Text('当前值')
              .fontSize(10)
              .fontColor('#6e7b8c')
            Text(this.currentText)
              .fontSize(16)
              .fontColor('#e6edf3')
          }
          .alignItems(HorizontalAlign.Start)
          Column() {
            Text('5 分钟后')
              .fontSize(10)
              .fontColor('#6e7b8c')
            Text(this.forecastText)
              .fontSize(16)
              .fontColor('#ffb454')
          }
          .alignItems(HorizontalAlign.Start)
          Column() {
            Text('趋势')
              .fontSize(10)
              .fontColor('#6e7b8c')
            Text(this.trendText)
              .fontSize(16)
              .fontColor(this.trendColor)
          }
          .alignItems(HorizontalAlign.Start)
          Blank()
          Text(this.framesText)
            .fontSize(11)
            .fontColor('#6e7b8c')
        }
        .width('100%')
        .padding({ left: 14, right: 14, top: 2, bottom: 8 })
        .alignItems(VerticalAlign.Bottom)
      }
    }
    .width('100%')
    .height('100%')
  }

  @Builder
  carPage() {
    Column({ space: 12 }) {
      Row({ space: 8 }) {
        TextInput({ text: this.carIp, placeholder: '小车 IP' })
          .type(InputType.Normal)
          .height(38)
          .layoutWeight(1)
          .backgroundColor('#161b22')
          .fontColor('#e6edf3')
          .onChange((v: string) => {
            this.carIp = v;
          })
        Button(this.carConnected ? '断开' : '连接')
          .height(38)
          .fontSize(13)
          .onClick(() => {
            this.toggleCarLink();
          })
      }
      .width('92%')

      Text(this.carStatus)
        .fontSize(12)
        .fontColor('#9db4d0')

      Column({ space: 6 }) {
        Row({ space: 10 }) {
          Button(this.aiDriveOn ? '退出 AI 接管' : 'AI 接管')
            .height(38)
            .fontSize(13)
            .backgroundColor(this.aiDriveOn ? '#7f2e2e' : '#1f4d8f')
            .onClick(() => {
              if (this.aiDriveOn) {
                this.aiDriveStop('AI 退出：手动退出', true);
              } else {
                this.aiDriveStart();
              }
            })
          Text('A*局部避障 · 手动优先')
            .fontSize(11)
            .fontColor('#8b949e')
        }
        Text(this.aiDriveStatus)
          .fontSize(11)
          .fontColor('#9db4d0')
          .textAlign(TextAlign.Center)
          .width('100%')
        Text(this.modelStateText)
          .fontSize(11)
          .fontColor(this.modelReady ? '#64e5bf' : '#ffc077')
          .textAlign(TextAlign.Center)
          .width('100%')
        Text(this.aiController === 'model'
          ? '当前控制器：GRALP 离散策略（试用）'
          : ('当前控制器：A* 规则 · ' + (this.shadowText.length > 0 ? this.shadowText : '影子未运行')))
          .fontSize(11)
          .fontColor('#9db4d0')
          .textAlign(TextAlign.Center)
          .width('100%')
        Text(this.modelInfoText.length > 0 ? ('模型建议：' + this.modelInfoText) : '')
          .fontSize(11)
          .fontColor('#9db4d0')
          .textAlign(TextAlign.Center)
          .width('100%')
        Button(this.aiController === 'model' ? '切回 A* 控制器' : '试用 GRALP 模型')
          .height(30)
          .fontSize(11)
          .backgroundColor(this.aiController === 'model' ? '#7f2e2e' : '#1f4d8f')
          .enabled(this.modelReady)
          .onClick(() => {
            if (this.aiDriveOn) {
              this.aiDriveStop('AI 停止：切换控制器', true);
            }
            this.aiController = this.aiController === 'model' ? 'astar' : 'model';
            this.aiDriveStatus = '控制器已切换：' + (this.aiController === 'model' ? 'GRALP 模型' : 'A*')
              + '（重新点击 AI 接管生效）';
          })
      }
      .width('92%')
      .padding({ left: 8, right: 8, top: 8, bottom: 8 })
      .backgroundColor('#141a22')
      .borderRadius(8)

      Column({ space: 8 }) {
        Button('▲ 前进')
          .width(160)
          .height(46)
          .onClick(() => {
            this.carCmd('0');
          })
        Row({ space: 8 }) {
          Button('◀ 左转')
            .width(150)
            .height(46)
            .onClick(() => {
              this.carCmd('2');
            })
          Button('■ 停止')
            .width(150)
            .height(46)
            .onClick(() => {
              this.carCmd('4');
            })
          Button('右转 ▶')
            .width(150)
            .height(46)
            .onClick(() => {
              this.carCmd('3');
            })
        }
        Button('▼ 后退')
          .width(160)
          .height(46)
          .onClick(() => {
            this.carCmd('1');
          })
      }

      Button('立即采样（q）')
        .height(38)
        .onClick(() => {
          this.carCmd('q');
        })

      Text('协议：TCP 5678 · 0 前进 / 1 后退 / 2 左转 / 3 右转 / 4 停止 / q 立即采样')
        .fontSize(11)
        .fontColor('#6e7b8c')
        .textAlign(TextAlign.Center)
        .padding({ left: 14, right: 14 })
    }
    .width('100%')
    .height('100%')
    .justifyContent(FlexAlign.Center)
  }

  @Builder
  mapPage() {
    Column({ space: 7 }) {
      Row() {
        Text(this.mapSourceText)
          .fontSize(11)
          .fontColor('#6e7b8c')
        Blank()
        Text('清空地图')
          .fontSize(11)
          .fontColor('#4da3ff')
          .padding({ left: 10, right: 4, top: 4, bottom: 4 })
          .onClick(() => {
            this.clearMap();
          })
      }
      .width('92%')

      Canvas(this.mapCtx)
        .width('92%')
        .layoutWeight(1)
        .backgroundColor('#0b0e13')
        .border({ width: 1, color: '#222a35', radius: 8 })
        .onReady(() => {
          this.mapReady = true;
          this.redraw();
        })

      Text(this.mapInfoText)
        .fontSize(12)
        .fontColor('#c9d5e5')
        .width('92%')
        .textAlign(TextAlign.Start)

      Text(this.mapLineText)
        .fontSize(12)
        .fontColor('#c9d5e5')
        .width('92%')
        .textAlign(TextAlign.Start)

      Text('以小车为原点的局部地图（无全局定位）；0°=左、90°=前、180°=右；数据来自现有 UDP 8888 JSON 帧。')
        .fontSize(10)
        .fontColor('#6e7b8c')
        .width('92%')
        .textAlign(TextAlign.Start)
    }
    .width('100%')
    .height('100%')
    .padding({ top: 10, bottom: 10 })
    .alignItems(HorizontalAlign.Center)
  }

  @Builder
  vehiclePage() {
    Row({ space: 6 }) {
      Column() {
        this.mapPage()
      }
      .layoutWeight(3)
      .height('100%')

      Column() {
        this.carPage()
      }
      .layoutWeight(2)
      .height('100%')
    }
    .width('100%')
    .height('100%')
    .padding({ left: 8, right: 8, top: 4, bottom: 6 })
    .alignItems(VerticalAlign.Top)
  }

  @Builder
  aiPage() {
    Scroll() {
      Column({ space: 12 }) {
        // -------- 1. KNN 环境检测：处理状态 + 分析入口 --------
        Row({ space: 18 }) {
          Row({ space: 10 }) {
            Text('')
              .width(14)
              .height(14)
              .backgroundColor(this.knnColor)
              .borderRadius(7)
            Column({ space: 2 }) {
              Text('KNN 环境检测')
                .fontSize(22)
                .fontWeight(FontWeight.Bold)
                .fontColor('#f2f7fd')
              Text(this.simOn ? '数据源：模拟数据' : '数据源：实车 UDP')
                .fontSize(14)
                .fontColor('#8fa9c4')
            }
            .alignItems(HorizontalAlign.Start)
          }
          .alignItems(VerticalAlign.Center)

          Column({ space: 4 }) {
            Text(this.knnState)
              .fontSize(28)
              .fontWeight(FontWeight.Bold)
              .fontColor(this.knnColor)
            Text(this.knnInfo)
              .fontSize(17)
              .fontColor('#cfe0f2')
          }
          .layoutWeight(1)
          .alignItems(HorizontalAlign.Start)

          Button('重新学习')
            .height(52)
            .width(150)
            .fontSize(19)
            .fontWeight(FontWeight.Bold)
            .backgroundColor('#2f6df6')
            .onClick(() => { this.resetKnn(); })
        }
        .width('94%')
        .padding({ left: 20, right: 20, top: 12, bottom: 12 })
        .backgroundColor('#132030')
        .border({ width: 1, color: '#2c4463', radius: 16 })
        .alignItems(VerticalAlign.Center)

        // -------- 2. 端侧 AI 推理 · 处理状态栏 --------
        Row({ space: 12 }) {
          Text('')
            .width(6)
            .height(22)
            .backgroundColor('#6fb4ff')
            .borderRadius(3)
          Text('端侧 AI 推理')
            .fontSize(20)
            .fontWeight(FontWeight.Bold)
            .fontColor('#6fb4ff')
          Text(this.aiModelSummary)
            .fontSize(16)
            .fontColor('#b8cde4')
          Blank()
          Text('模型 v2 · 在线学习')
            .fontSize(14)
            .fontColor('#9fc7ef')
            .padding({ left: 12, right: 12, top: 6, bottom: 6 })
            .backgroundColor('#152335')
            .borderRadius(14)
        }
        .width('94%')
        .alignItems(VerticalAlign.Center)

        // -------- 3. 结论与预测（左） / 模型与统计（右） --------
        Row({ space: 14 }) {
          Column({ space: 12 }) {
            // 综合建议（结论突出卡）
            Column({ space: 8 }) {
              Row({ space: 10 }) {
                Text('综合建议')
                  .fontSize(19)
                  .fontWeight(FontWeight.Bold)
                  .fontColor('#f2f7fd')
                Text('AI 结论')
                  .fontSize(13)
                  .fontWeight(FontWeight.Bold)
                  .fontColor('#0a1018')
                  .padding({ left: 10, right: 10, top: 4, bottom: 4 })
                  .backgroundColor('#4be0a8')
                  .borderRadius(10)
              }
              .alignItems(VerticalAlign.Center)
              Text(this.aiAdvice)
                .fontSize(21)
                .fontColor('#eaf3ff')
                .lineHeight(32)
                .width('100%')
            }
            .width('100%')
            .alignItems(HorizontalAlign.Start)
            .padding({ left: 18, right: 18, top: 12, bottom: 12 })
            .backgroundColor('#16304a')
            .border({ width: 1, color: '#3b6ea6', radius: 16 })

            Row({ space: 12 }) {
              // 环境舒适度
              Column({ space: 6 }) {
                Text('环境舒适度')
                  .fontSize(17)
                  .fontColor('#b8cde4')
                  .width('100%')
                Text(this.aiComfort)
                  .fontSize(36)
                  .fontWeight(FontWeight.Bold)
                  .fontColor('#6fb4ff')
                Text(this.aiComfortDetail)
                  .fontSize(15)
                  .fontColor('#b8cde4')
                  .lineHeight(22)
                  .width('100%')
              }
              .layoutWeight(1)
              .alignItems(HorizontalAlign.Start)
              .padding({ left: 16, right: 16, top: 12, bottom: 12 })
              .backgroundColor('#132030')
              .border({ width: 1, color: '#28405c', radius: 16 })

              // 环境状态识别
              Column({ space: 4 }) {
                Text('环境状态识别 · softmax（固定权重）')
                  .fontSize(17)
                  .fontColor('#b8cde4')
                  .width('100%')
                Text(this.aiClassTop)
                  .fontSize(30)
                  .fontWeight(FontWeight.Bold)
                  .fontColor('#6fb4ff')
                ForEach(this.aiClassRows, (row: string, idx: number) => {
                  Text(row)
                    .fontSize(15)
                    .fontColor('#d6e4f5')
                    .lineHeight(23)
                    .width('100%')
                }, (row: string, idx: number) => idx.toString())
              }
              .layoutWeight(1)
              .alignItems(HorizontalAlign.Start)
              .padding({ left: 16, right: 16, top: 12, bottom: 12 })
              .backgroundColor('#132030')
              .border({ width: 1, color: '#28405c', radius: 16 })
            }
            .width('100%')
            .alignItems(VerticalAlign.Top)

            // 5 分钟预测
            Column({ space: 4 }) {
              Text('5 分钟预测 · 线性回归（最近 60 帧）')
                .fontSize(17)
                .fontColor('#b8cde4')
                .width('100%')
              ForEach(this.aiRows, (row: string, idx: number) => {
                Text(row)
                  .fontSize(17)
                  .fontColor('#e6eef8')
                  .lineHeight(26)
                  .width('100%')
              }, (row: string, idx: number) => idx.toString())
            }
            .width('100%')
            .alignItems(HorizontalAlign.Start)
            .padding({ left: 16, right: 16, top: 12, bottom: 12 })
            .backgroundColor('#132030')
            .border({ width: 1, color: '#28405c', radius: 16 })
          }
          .layoutWeight(1)
          .alignItems(HorizontalAlign.Start)

          Column({ space: 12 }) {
            // AR(2)
            Column({ space: 4 }) {
              Text('AR(2) 时序模型 · 一步预测')
                .fontSize(17)
                .fontColor('#b8cde4')
                .width('100%')
              Text(this.aiArNext)
                .fontSize(32)
                .fontWeight(FontWeight.Bold)
                .fontColor('#6fb4ff')
              Text(this.aiArDetail)
                .fontSize(15)
                .fontColor('#cfe0f2')
                .lineHeight(22)
                .width('100%')
            }
            .width('100%')
            .alignItems(HorizontalAlign.Start)
            .padding({ left: 16, right: 16, top: 12, bottom: 12 })
            .backgroundColor('#132030')
            .border({ width: 1, color: '#28405c', radius: 16 })

            // 多元回归
            Column({ space: 4 }) {
              Text('多元回归模型 · ΔT ← 气温/湿度/照度')
                .fontSize(17)
                .fontColor('#b8cde4')
                .width('100%')
              Text(this.aiMultiDetail)
                .fontSize(16)
                .fontColor('#e6eef8')
                .lineHeight(24)
                .width('100%')
              Text(this.aiMultiMetrics)
                .fontSize(15)
                .fontColor('#b8cde4')
                .lineHeight(22)
                .width('100%')
            }
            .width('100%')
            .alignItems(HorizontalAlign.Start)
            .padding({ left: 16, right: 16, top: 12, bottom: 12 })
            .backgroundColor('#132030')
            .border({ width: 1, color: '#28405c', radius: 16 })

            // 异常事件记录
            Column({ space: 4 }) {
              Text('异常事件记录')
                .fontSize(17)
                .fontColor('#b8cde4')
                .width('100%')
              Text(this.aiAnomaly)
                .fontSize(21)
                .fontWeight(FontWeight.Bold)
                .fontColor('#ffb454')
              ForEach(this.aiEvents, (row: string, idx: number) => {
                Text(row)
                  .fontSize(15)
                  .fontColor('#a9c0da')
                  .lineHeight(22)
                  .width('100%')
              }, (row: string, idx: number) => idx.toString())
            }
            .width('100%')
            .alignItems(HorizontalAlign.Start)
            .padding({ left: 16, right: 16, top: 12, bottom: 12 })
            .backgroundColor('#132030')
            .border({ width: 1, color: '#28405c', radius: 16 })

            // 特征统计
            Column({ space: 2 }) {
              Text('特征统计（最近 60 帧）')
                .fontSize(17)
                .fontColor('#b8cde4')
                .width('100%')
              ForEach(this.aiStats, (row: string, idx: number) => {
                Text(row)
                  .fontSize(15)
                  .fontColor('#d6e4f5')
                  .lineHeight(25)
                  .width('100%')
              }, (row: string, idx: number) => idx.toString())
            }
            .width('100%')
            .alignItems(HorizontalAlign.Start)
            .padding({ left: 16, right: 16, top: 12, bottom: 12 })
            .backgroundColor('#132030')
            .border({ width: 1, color: '#28405c', radius: 16 })
          }
          .layoutWeight(1)
          .alignItems(HorizontalAlign.Start)
        }
        .width('94%')
        .alignItems(VerticalAlign.Top)

        // -------- 4. 模型信息 --------
        Column({ space: 3 }) {
          Text('模型信息')
            .fontSize(17)
            .fontWeight(FontWeight.Bold)
            .fontColor('#b8cde4')
            .width('100%')
          Text('输入：8 个物理量；窗口 60 帧；更新 1 Hz')
            .fontSize(15)
            .fontColor('#cfe0f2')
            .width('100%')
          Text('模型：AR(2) / 多元回归（在线最小二乘）；softmax 判别；z-score 异常')
            .fontSize(15)
            .fontColor('#cfe0f2')
            .width('100%')
          Text('部署：ArkTS 端内推理；MindSpore Lite 推理接口预留')
            .fontSize(15)
            .fontColor('#cfe0f2')
            .width('100%')
        }
        .width('94%')
        .alignItems(HorizontalAlign.Start)
        .padding({ left: 18, right: 18, top: 10, bottom: 10 })
        .backgroundColor('#101c2c')
        .border({ width: 1, color: '#243a54', radius: 14 })
      }
      .width('100%')
      .padding({ top: 10, bottom: 16 })
      .alignItems(HorizontalAlign.Center)
    }
    .width('100%')
    .height('100%')
    .scrollBar(BarState.Off)
    .align(Alignment.Top)
  }

  build() {
    Column() {
      Row() {
        Text(this.pageTitle())
          .fontSize(19)
          .fontWeight(FontWeight.Bold)
          .fontColor('#ffffff')
        Blank()
        Text(this.aiDriveOn ? 'AI 接管中' : this.status)
          .fontSize(11)
          .fontColor(this.aiDriveOn ? '#ffb454' : '#9db4d0')
      }
      .width('100%')
      .padding({ left: 14, right: 14, top: 8, bottom: 4 })

      Column() {
        if (this.pageIdx === 0) {
          this.modelPage()
        } else if (this.pageIdx === 1) {
          this.vehiclePage()
        } else {
          this.aiPage()
        }
      }
      .width('100%')
      .layoutWeight(1)

      Row() {
        ForEach(NAV_LABELS, (label: string, i: number) => {
          Text(label)
            .fontSize(13)
            .fontColor(this.pageIdx === i ? '#ffffff' : '#8b949e')
            .fontWeight(this.pageIdx === i ? FontWeight.Bold : FontWeight.Normal)
            .textAlign(TextAlign.Center)
            .layoutWeight(1)
            .padding({ top: 9, bottom: 9 })
            .onClick(() => {
              if (i !== this.pageIdx) {
                this.mapReady = false;
              }
              this.pageIdx = i;
              if (i === 0) {
                this.ready = false;
              }
              this.redraw();
            })
        }, (label: string) => label)
      }
      .width('100%')
      .backgroundColor('#11161f')
      .border({ width: { top: 1 }, color: '#222a35' })
    }
    .width('100%')
    .height('100%')
    .backgroundColor('#0e1116')
  }
}
