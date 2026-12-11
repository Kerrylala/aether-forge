/**
 * AetherForge Main Workbench Controller & Dual-Layer 60FPS Renderer
 */

import { LUTS } from './core/colormaps.mjs';
import { PRESET_CATALOG } from './core/presets.mjs';
import { CELL_SOLID, CELL_HEATER, CELL_COOLER, CELL_JET } from './core/cfd.mjs';
import { PASSIVE_SOLID, PASSIVE_VOID } from './core/fea.mjs';

// --- State ---
const state = {
  mode: 'cfd',             // 'cfd' | 'fea'
  presetId: 'naca-airfoil',
  running: true,
  cfdView: 'velocity',     // 'velocity' | 'thermal' | 'vorticity' | 'pressure' | 'smoke'
  feaView: 'topology',     // 'topology' | 'stress'
  cfdTool: 'wall',
  feaTool: 'void',
  brushRadius: 4.0,
  showParticles: true,
  showVectors: false,
  showForces: true,
  soundEnabled: false,
  cfdFrame: null,
  feaFrame: null,
  cfdHistory: [],          // [{ cl, cd, avgTemp }]
  feaHistory: [],          // [{ compliance, maxChange }]
  pointer: { active: false, down: false, gx: 0, gy: 0, clientX: 0, clientY: 0 },
};

// --- DOM Elements ---
const el = {
  fieldCanvas: document.getElementById('fieldCanvas'),
  overlayCanvas: document.getElementById('overlayCanvas'),
  canvasStage: document.getElementById('canvasStage'),
  probeHud: document.getElementById('probeHud'),
  colorbarCanvas: document.getElementById('colorbarCanvas'),
  colorbarMin: document.getElementById('colorbarMin'),
  colorbarMax: document.getElementById('colorbarMax'),
  colorbarTitle: document.getElementById('colorbarTitle'),
  meshInfo: document.getElementById('meshInfo'),
  fpsCounter: document.getElementById('fpsCounter'),
  stepCounter: document.getElementById('stepCounter'),
  presetList: document.getElementById('presetList'),
  cfdControls: document.getElementById('cfdControls'),
  feaControls: document.getElementById('feaControls'),
  cfdViewTabs: document.getElementById('cfdViewTabs'),
  feaViewTabs: document.getElementById('feaViewTabs'),
  cfdOverlayToggles: document.getElementById('cfdOverlayToggles'),
  btnModeCFD: document.getElementById('btnModeCFD'),
  btnModeFEA: document.getElementById('btnModeFEA'),
  btnPlayPause: document.getElementById('btnPlayPause'),
  playIcon: document.getElementById('playIcon'),
  playLabel: document.getElementById('playLabel'),
  telemetryTitle: document.getElementById('telemetryTitle'),
  kpi1Label: document.getElementById('kpi1Label'),
  kpi1Val: document.getElementById('kpi1Val'),
  kpi2Label: document.getElementById('kpi2Label'),
  kpi2Val: document.getElementById('kpi2Val'),
  kpi3Label: document.getElementById('kpi3Label'),
  kpi3Val: document.getElementById('kpi3Val'),
  kpi4Label: document.getElementById('kpi4Label'),
  kpi4Val: document.getElementById('kpi4Val'),
  kpi5Label: document.getElementById('kpi5Label'),
  kpi5Val: document.getElementById('kpi5Val'),
  kpi6Label: document.getElementById('kpi6Label'),
  kpi6Val: document.getElementById('kpi6Val'),
  chartTitle: document.getElementById('chartTitle'),
  chartLegend: document.getElementById('chartLegend'),
  telemetryChart: document.getElementById('telemetryChart'),
  projectList: document.getElementById('projectList'),
  projectCountBadge: document.getElementById('projectCountBadge'),
  inpProjectName: document.getElementById('inpProjectName'),
  runtimeBadge: document.getElementById('runtimeBadge'),
};

const fieldCtx = el.fieldCanvas.getContext('2d', { alpha: false });
const overlayCtx = el.overlayCanvas.getContext('2d');

// Offscreen native-grid buffer for crisp hardware-accelerated bilinear upscaling
const offCanvas = document.createElement('canvas');
const offCtx = offCanvas.getContext('2d');
let offImageData = null;

// --- Lagrangian Streamline Particles (3,200 particles) ---
const NUM_PARTICLES = 3200;
const partX = new Float32Array(NUM_PARTICLES);
const partY = new Float32Array(NUM_PARTICLES);
const partPrevX = new Float32Array(NUM_PARTICLES);
const partPrevY = new Float32Array(NUM_PARTICLES);
const partAge = new Uint16Array(NUM_PARTICLES);

function resetParticles(nx = 200, ny = 100) {
  for (let i = 0; i < NUM_PARTICLES; i++) {
    partX[i] = Math.random() * (nx - 2) + 1;
    partY[i] = Math.random() * (ny - 4) + 2;
    partPrevX[i] = partX[i];
    partPrevY[i] = partY[i];
    partAge[i] = (Math.random() * 140) | 0;
  }
}
resetParticles();

// --- WebAudio Procedural Wind-Tunnel & Solver Acoustic Telemetry ---
let audioCtx = null;
let windGain = null;
let harmonicOsc = null;
let harmonicGain = null;

function initAudio() {
  if (audioCtx) return;
  const AC = window.AudioContext || window.webkitAudioContext;
  if (!AC) return;
  audioCtx = new AC();

  // Filtered pink-like airflow noise
  const bufSize = audioCtx.sampleRate * 2;
  const noiseBuf = audioCtx.createBuffer(1, bufSize, audioCtx.sampleRate);
  const out = noiseBuf.getChannelData(0);
  let b0 = 0, b1 = 0, b2 = 0;
  for (let i = 0; i < bufSize; i++) {
    const white = Math.random() * 2 - 1;
    b0 = 0.997 * b0 + white * 0.029;
    b1 = 0.985 * b1 + white * 0.032;
    b2 = 0.950 * b2 + white * 0.048;
    out[i] = (b0 + b1 + b2) * 0.35;
  }
  const noiseNode = audioCtx.createBufferSource();
  noiseNode.buffer = noiseBuf;
  noiseNode.loop = true;

  const filter = audioCtx.createBiquadFilter();
  filter.type = 'bandpass';
  filter.frequency.value = 260;
  filter.Q.value = 1.8;

  windGain = audioCtx.createGain();
  windGain.gain.value = 0.0;

  noiseNode.connect(filter);
  filter.connect(windGain);
  windGain.connect(audioCtx.destination);
  noiseNode.start();

  // Subtle turbine / solver harmonic hum
  harmonicOsc = audioCtx.createOscillator();
  harmonicOsc.type = 'sine';
  harmonicOsc.frequency.value = 110;
  harmonicGain = audioCtx.createGain();
  harmonicGain.gain.value = 0.0;
  harmonicOsc.connect(harmonicGain);
  harmonicGain.connect(audioCtx.destination);
  harmonicOsc.start();
}

function updateAudioTelemetry() {
  if (!audioCtx || !state.soundEnabled || !state.running) {
    if (windGain) windGain.gain.setTargetAtTime(0, audioCtx?.currentTime || 0, 0.08);
    if (harmonicGain) harmonicGain.gain.setTargetAtTime(0, audioCtx?.currentTime || 0, 0.08);
    return;
  }
  const now = audioCtx.currentTime;
  if (state.mode === 'cfd' && state.cfdFrame) {
    const t = state.cfdFrame.telemetry;
    const spdNorm = Math.min(1, (t.maxSpeed || 1) / 5.5);
    windGain.gain.setTargetAtTime(0.035 + spdNorm * 0.075, now, 0.1);
    harmonicOsc.frequency.setTargetAtTime(85 + spdNorm * 125 + Math.min(40, t.maxVorticity * 0.2), now, 0.1);
    harmonicGain.gain.setTargetAtTime(0.014, now, 0.1);
  } else if (state.mode === 'fea' && state.feaFrame) {
    windGain.gain.setTargetAtTime(0.01, now, 0.1);
    harmonicOsc.frequency.setTargetAtTime(140 + (state.feaFrame.metrics.iteration % 40) * 3, now, 0.08);
    harmonicGain.gain.setTargetAtTime(state.feaFrame.converged ? 0.004 : 0.018, now, 0.1);
  }
}

function showToast(msg) {
  const container = document.getElementById('toastContainer');
  const item = document.createElement('div');
  item.className = 'toast';
  item.textContent = msg;
  container.appendChild(item);
  setTimeout(() => item.remove(), 3400);
}

// --- Web Worker Setup ---
const worker = new Worker(new URL('./sim-worker.mjs', import.meta.url), { type: 'module' });
let pendingWorkerSweepResolve = null;

worker.onmessage = (ev) => {
  const msg = ev.data || {};
  if (msg.type === 'cfdFrame') {
    state.cfdFrame = msg;
    updateCFDKPIs(msg.telemetry);
  } else if (msg.type === 'feaFrame') {
    state.feaFrame = msg;
    updateFEAKPIs(msg.metrics, msg.nelx, msg.nely, msg.converged);
  } else if (msg.type === 'switchedToCFDFromTopology') {
    switchUIMode('cfd');
    setCFDView(msg.asHeater ? 'thermal' : 'velocity');
    showToast(
      msg.asHeater
        ? '已将 SIMP 拓扑优化结构作为 90°C 共轭散热体导入风洞！'
        : '已将 SIMP 拓扑优化结构导入气动风洞进行绕流测试！'
    );
  } else if (msg.type === 'blueprintExported') {
    persistBlueprintToServer(msg);
  } else if (msg.type === 'cadExportReady') {
    downloadTextFile(msg.filename, msg.content, msg.format === 'svg' ? 'image/svg+xml' : 'application/dxf');
    showToast(`已导出高精度 CAD 文件: ${msg.filename}`);
  } else if (msg.type === 'polarSweepDone') {
    if (pendingWorkerSweepResolve) {
      pendingWorkerSweepResolve(msg);
      pendingWorkerSweepResolve = null;
    }
  }
};

// --- Responsive Aspect-Locked Stage Sizing (2:1 Domain Aspect Ratio) ---
function resizeStage() {
  const rect = el.canvasStage.getBoundingClientRect();
  const availW = Math.max(320, rect.width - 28);
  const availH = Math.max(180, rect.height - 28);
  let w = availW;
  let h = w * 0.5;
  if (h > availH) {
    h = availH;
    w = h * 2.0;
  }
  w = Math.floor(w);
  h = Math.floor(h);

  const dpr = Math.min(window.devicePixelRatio || 1, 2);
  for (const c of [el.fieldCanvas, el.overlayCanvas]) {
    c.style.width = `${w}px`;
    c.style.height = `${h}px`;
    c.width = Math.floor(w * dpr);
    c.height = Math.floor(h * dpr);
  }
  overlayCtx.setTransform(dpr, 0, 0, dpr, 0, 0);
  drawColorbar();
}
window.addEventListener('resize', resizeStage);

// --- Colorbar Legend ---
function getActiveColormapMeta() {
  if (state.mode === 'cfd') {
    const p = state.cfdFrame?.params;
    switch (state.cfdView) {
      case 'thermal':
        return {
          lut: 'thermal',
          min: `${(p?.coolerTemp ?? 8).toFixed(0)}°C`,
          max: `${(p?.heaterTemp ?? 88).toFixed(0)}°C`,
          title: '共轭温度场 T (°C)',
        };
      case 'vorticity':
        return {
          lut: 'vorticity',
          min: '-45 s⁻¹',
          max: '+45 s⁻¹',
          title: '涡量旋度 ω = ∇×u',
        };
      case 'pressure':
        return {
          lut: 'coolwarm',
          min: '-Cp (低压吸力)',
          max: '+Cp (驻点高压)',
          title: '动压系数分布 Cp',
        };
      case 'smoke':
        return {
          lut: 'turbo',
          min: '0.0',
          max: '1.0',
          title: '风洞示踪烟流浓度',
        };
      default:
        return {
          lut: 'turbo',
          min: '0.0 m/s',
          max: `${((p?.inflowSpeed ?? 2.5) * 1.65).toFixed(1)} m/s`,
          title: '流体速度幅值 |U|',
        };
    }
  } else {
    if (state.feaView === 'stress') {
      return {
        lut: 'stress',
        min: '0.0',
        max: `${(state.feaFrame?.metrics?.maxVonMises || 1.0).toFixed(2)} MPa*`,
        title: 'Von Mises 等效应力分布',
      };
    }
    return {
      lut: 'turbo',
      min: 'Void (0.0)',
      max: 'Solid (1.0)',
      title: 'SIMP 相对材料密度 ρ + CAD 等值线',
    };
  }
}

function drawColorbar() {
  const meta = getActiveColormapMeta();
  const lut = LUTS[meta.lut] || LUTS.turbo;
  const ctx = el.colorbarCanvas.getContext('2d');
  const w = el.colorbarCanvas.width;
  const h = el.colorbarCanvas.height;
  const img = ctx.createImageData(w, h);
  for (let x = 0; x < w; x++) {
    const idx = Math.min(255, Math.floor((x / (w - 1)) * 255)) * 3;
    const r = lut[idx], g = lut[idx + 1], b = lut[idx + 2];
    for (let y = 0; y < h; y++) {
      const p = (y * w + x) * 4;
      img.data[p] = r;
      img.data[p + 1] = g;
      img.data[p + 2] = b;
      img.data[p + 3] = 255;
    }
  }
  ctx.putImageData(img, 0, 0);
  el.colorbarMin.textContent = meta.min;
  el.colorbarMax.textContent = meta.max;
  el.colorbarTitle.textContent = meta.title;
}

// --- Render CFD Field & Overlays ---
function renderCFD() {
  const frame = state.cfdFrame;
  if (!frame) return;
  const { nx, ny, speed, temp, curl, p, smoke, cellType, u, v, params, telemetry } = frame;

  if (offCanvas.width !== nx || offCanvas.height !== ny) {
    offCanvas.width = nx;
    offCanvas.height = ny;
    offImageData = offCtx.createImageData(nx, ny);
  }

  const data = offImageData.data;
  const view = state.cfdView;
  const lutName =
    view === 'thermal'
      ? 'thermal'
      : view === 'vorticity'
      ? 'vorticity'
      : view === 'pressure'
      ? 'coolwarm'
      : 'turbo';
  const lut = LUTS[lutName];

  const uMax = Math.max(0.6, params.inflowSpeed * 1.65);
  const tMin = Math.min(params.coolerTemp, params.ambientTemp - 4);
  const tSpan = Math.max(5, params.heaterTemp - tMin);
  const qScale = Math.max(0.4, 0.85 * 1.225 * params.inflowSpeed * params.inflowSpeed);

  for (let c = 0; c < nx * ny; c++) {
    const p4 = c * 4;
    const ct = cellType[c];

    if (ct === CELL_SOLID) {
      // Brushed aerospace titanium obstacle shading
      const gx = c % nx;
      const gy = (c / nx) | 0;
      const sheen = ((gx + gy) & 1) * 4;
      data[p4] = 56 + sheen;
      data[p4 + 1] = 68 + sheen;
      data[p4 + 2] = 88 + sheen;
      data[p4 + 3] = 255;
      continue;
    }
    if (ct === CELL_HEATER) {
      data[p4] = 246;
      data[p4 + 1] = 92;
      data[p4 + 2] = 38;
      data[p4 + 3] = 255;
      continue;
    }
    if (ct === CELL_COOLER) {
      data[p4] = 36;
      data[p4 + 1] = 188;
      data[p4 + 2] = 248;
      data[p4 + 3] = 255;
      continue;
    }
    if (ct === CELL_JET) {
      data[p4] = 52;
      data[p4 + 1] = 211;
      data[p4 + 2] = 153;
      data[p4 + 3] = 255;
      continue;
    }

    let norm = 0;
    if (view === 'velocity') {
      norm = speed[c] / uMax;
    } else if (view === 'thermal') {
      norm = (temp[c] - tMin) / tSpan;
    } else if (view === 'vorticity') {
      norm = 0.5 + curl[c] / 95.0;
    } else if (view === 'pressure') {
      norm = 0.5 + p[c] / (2.2 * qScale);
    } else if (view === 'smoke') {
      const s = Math.min(1, Math.max(0, smoke[c]));
      data[p4] = Math.round(12 + s * 185);
      data[p4 + 1] = Math.round(18 + s * 228);
      data[p4 + 2] = Math.round(30 + s * 245);
      data[p4 + 3] = 255;
      continue;
    }

    const ci = (norm <= 0 ? 0 : norm >= 1 ? 255 : (norm * 255) | 0) * 3;
    // Subtle smoke shimmer modulation on velocity view
    const boost = view === 'velocity' ? smoke[c] * 22 : 0;
    data[p4] = Math.min(255, lut[ci] + boost);
    data[p4 + 1] = Math.min(255, lut[ci + 1] + boost);
    data[p4 + 2] = Math.min(255, lut[ci + 2] + boost);
    data[p4 + 3] = 255;
  }

  offCtx.putImageData(offImageData, 0, 0);
  fieldCtx.imageSmoothingEnabled = true;
  fieldCtx.imageSmoothingQuality = 'high';
  fieldCtx.drawImage(offCanvas, 0, 0, el.fieldCanvas.width, el.fieldCanvas.height);

  // --- Overlay Layer (Streamline Particles, Vectors, Lift/Drag Arrows, Brush) ---
  const cssW = parseFloat(el.overlayCanvas.style.width) || 800;
  const cssH = parseFloat(el.overlayCanvas.style.height) || 400;
  overlayCtx.clearRect(0, 0, cssW, cssH);

  const scaleX = cssW / nx;
  const scaleY = cssH / ny;

  // 1. Lagrangian Streamline Particles
  if (state.showParticles) {
    overlayCtx.lineWidth = 1.25;
    overlayCtx.strokeStyle =
      view === 'thermal' ? 'rgba(255, 245, 220, 0.52)' : 'rgba(224, 248, 255, 0.52)';
    overlayCtx.beginPath();

    for (let k = 0; k < NUM_PARTICLES; k++) {
      if (state.running) {
        const gx = partX[k];
        const gy = partY[k];
        const gi = Math.max(0, Math.min(nx - 1, gx | 0));
        const gj = Math.max(0, Math.min(ny - 1, gy | 0));
        const c = gj * nx + gi;

        partPrevX[k] = gx;
        partPrevY[k] = gy;

        if (
          cellType[c] !== 0 && cellType[c] !== CELL_JET ||
          partAge[k] > 170 ||
          gx >= nx - 2 ||
          gx <= 0.5 ||
          gy <= 1.2 ||
          gy >= ny - 1.5
        ) {
          // Respawn preferentially along left wind-tunnel inlet or active jets
          partX[k] = Math.random() < 0.72 ? 1.2 + Math.random() * 6 : Math.random() * (nx - 4) + 2;
          partY[k] = 2 + Math.random() * (ny - 4);
          partPrevX[k] = partX[k];
          partPrevY[k] = partY[k];
          partAge[k] = 0;
          continue;
        }

        const ux = 0.5 * (u[gj * (nx + 1) + gi] + u[gj * (nx + 1) + gi + 1]);
        const uy = 0.5 * (v[gj * nx + gi] + v[(gj + 1) * nx + gi]);
        partX[k] = gx + ux * 0.42;
        partY[k] = gy + uy * 0.42;
        partAge[k]++;
      }

      const x0 = partPrevX[k] * scaleX;
      const y0 = partPrevY[k] * scaleY;
      const x1 = partX[k] * scaleX;
      const y1 = partY[k] * scaleY;
      // Trail elongation proportional to local speed
      const dx = (x1 - x0) * 2.4;
      const dy = (y1 - y0) * 2.4;
      overlayCtx.moveTo(x1 - dx, y1 - dy);
      overlayCtx.lineTo(x1, y1);
    }
    overlayCtx.stroke();
  }

  // 2. Velocity Vector Field
  if (state.showVectors) {
    overlayCtx.strokeStyle = 'rgba(248, 250, 252, 0.58)';
    overlayCtx.lineWidth = 1.0;
    overlayCtx.beginPath();
    const stride = 7;
    for (let j = 4; j < ny - 4; j += stride) {
      for (let i = 4; i < nx - 4; i += stride) {
        const c = j * nx + i;
        if (cellType[c] !== 0) continue;
        const ux = 0.5 * (u[j * (nx + 1) + i] + u[j * (nx + 1) + i + 1]);
        const uy = 0.5 * (v[j * nx + i] + v[(j + 1) * nx + i]);
        const mag = Math.hypot(ux, uy);
        if (mag < 0.05) continue;
        const px = (i + 0.5) * scaleX;
        const py = (j + 0.5) * scaleY;
        const len = Math.min(stride * scaleX * 0.85, (mag / uMax) * stride * scaleX * 1.1);
        const tx = px + (ux / mag) * len;
        const ty = py + (uy / mag) * len;
        overlayCtx.moveTo(px, py);
        overlayCtx.lineTo(tx, ty);
      }
    }
    overlayCtx.stroke();
  }

  // 3. Aerodynamic Resultant Force Vector HUD (Lift & Drag on obstacle centroid)
  if (state.showForces && telemetry.obstacleCells > 12) {
    let sumI = 0, sumJ = 0, cnt = 0;
    for (let j = 2; j < ny - 2; j += 2) {
      for (let i = 2; i < nx - 2; i += 2) {
        const ct = cellType[j * nx + i];
        if (ct === CELL_SOLID || ct === CELL_HEATER || ct === CELL_COOLER) {
          sumI += i;
          sumJ += j;
          cnt++;
        }
      }
    }
    if (cnt > 0) {
      const cx = (sumI / cnt) * scaleX;
      const cy = (sumJ / cnt) * scaleY;
      const liftPx = Math.max(-95, Math.min(95, telemetry.cl * 48));
      const dragPx = Math.max(-95, Math.min(95, telemetry.cd * 68));

      // Lift Vector (Cyan, upward = -y)
      drawArrow(overlayCtx, cx, cy, cx, cy - liftPx, '#22d3ee', `L (CL=${telemetry.cl.toFixed(2)})`);
      // Drag Vector (Amber, rightward = +x)
      drawArrow(overlayCtx, cx, cy, cx + dragPx, cy, '#f59e0b', `D (CD=${telemetry.cd.toFixed(2)})`);
    }
  }

  // 4. Interactive Brush Cursor Preview
  if (state.pointer.active) {
    overlayCtx.strokeStyle = 'rgba(34, 211, 238, 0.85)';
    overlayCtx.lineWidth = 1.4;
    overlayCtx.beginPath();
    overlayCtx.arc(
      state.pointer.gx * scaleX,
      state.pointer.gy * scaleY,
      state.brushRadius * scaleX,
      0,
      Math.PI * 2
    );
    overlayCtx.stroke();
  }
}

function drawArrow(ctx, x0, y0, x1, y1, color, label) {
  const dx = x1 - x0;
  const dy = y1 - y0;
  const len = Math.hypot(dx, dy);
  if (len < 6) return;

  ctx.save();
  ctx.strokeStyle = color;
  ctx.fillStyle = color;
  ctx.lineWidth = 2.2;
  ctx.beginPath();
  ctx.moveTo(x0, y0);
  ctx.lineTo(x1, y1);
  ctx.stroke();

  const ang = Math.atan2(dy, dx);
  ctx.beginPath();
  ctx.moveTo(x1, y1);
  ctx.lineTo(x1 - 8 * Math.cos(ang - 0.45), y1 - 8 * Math.sin(ang - 0.45));
  ctx.lineTo(x1 - 8 * Math.cos(ang + 0.45), y1 - 8 * Math.sin(ang + 0.45));
  ctx.closePath();
  ctx.fill();

  if (label) {
    ctx.font = '600 11px Consolas, monospace';
    ctx.fillStyle = '#070b12';
    ctx.fillText(label, x1 + 7, y1 + 4);
    ctx.fillStyle = color;
    ctx.fillText(label, x1 + 6, y1 + 3);
  }
  ctx.restore();
}

// --- Render FEA Topology & Marching-Squares CAD Contours ---
function renderFEA() {
  const frame = state.feaFrame;
  if (!frame) return;
  const { nelx, nely, rho, vonMises, passive, fixedDof, forces, contours, metrics } = frame;

  if (offCanvas.width !== nelx || offCanvas.height !== nely) {
    offCanvas.width = nelx;
    offCanvas.height = nely;
    offImageData = offCtx.createImageData(nelx, nely);
  }

  const data = offImageData.data;
  const isStress = state.feaView === 'stress';
  const lut = isStress ? LUTS.stress : LUTS.turbo;
  const maxVM = Math.max(1e-4, metrics.maxVonMises || 1.0);

  for (let e = 0; e < nelx * nely; e++) {
    const p4 = e * 4;
    const r = rho[e];

    if (passive[e] === PASSIVE_VOID && r < 0.05) {
      data[p4] = 8;
      data[p4 + 1] = 12;
      data[p4 + 2] = 20;
      data[p4 + 3] = 255;
      continue;
    }

    if (isStress) {
      const norm = Math.min(1, vonMises[e] / (maxVM * 0.88));
      const ci = ((norm * 255) | 0) * 3;
      const fade = r < 0.15 ? 0.25 : 1.0;
      data[p4] = lut[ci] * fade;
      data[p4 + 1] = lut[ci + 1] * fade;
      data[p4 + 2] = lut[ci + 2] * fade;
      data[p4 + 3] = 255;
    } else {
      // Crisp engineering cyan-white density shader on deep blueprint navy
      if (r < 0.08) {
        data[p4] = 10;
        data[p4 + 1] = 15;
        data[p4 + 2] = 26;
      } else {
        const s = Math.pow(Math.min(1, r), 0.85);
        data[p4] = Math.round(14 + s * 46);
        data[p4 + 1] = Math.round(32 + s * 190);
        data[p4 + 2] = Math.round(58 + s * 184);
      }
      data[p4 + 3] = 255;
    }
  }

  offCtx.putImageData(offImageData, 0, 0);
  fieldCtx.imageSmoothingEnabled = true;
  fieldCtx.imageSmoothingQuality = 'high';
  fieldCtx.drawImage(offCanvas, 0, 0, el.fieldCanvas.width, el.fieldCanvas.height);

  // Overlay: Blueprint Grid, Marching-Squares CAD Contour, Supports & Load Vectors
  const cssW = parseFloat(el.overlayCanvas.style.width) || 800;
  const cssH = parseFloat(el.overlayCanvas.style.height) || 400;
  overlayCtx.clearRect(0, 0, cssW, cssH);

  const sx = cssW / nelx;
  const sy = cssH / nely;

  // Subtle CAD millimeter grid
  overlayCtx.strokeStyle = 'rgba(56, 189, 248, 0.07)';
  overlayCtx.lineWidth = 1;
  overlayCtx.beginPath();
  for (let i = 0; i <= nelx; i += 4) {
    overlayCtx.moveTo(i * sx, 0);
    overlayCtx.lineTo(i * sx, cssH);
  }
  for (let j = 0; j <= nely; j += 4) {
    overlayCtx.moveTo(0, j * sy);
    overlayCtx.lineTo(cssW, j * sy);
  }
  overlayCtx.stroke();

  // Marching Squares Smoothed CAD Iso-Contour (rho = 0.46)
  if (contours && contours.length > 0) {
    overlayCtx.strokeStyle = isStress ? 'rgba(255,255,255,0.45)' : '#f8fafc';
    overlayCtx.lineWidth = 1.9;
    overlayCtx.beginPath();
    for (let i = 0; i < contours.length; i++) {
      const seg = contours[i];
      overlayCtx.moveTo(seg[0] * sx, seg[1] * sy);
      overlayCtx.lineTo(seg[2] * sx, seg[3] * sy);
    }
    overlayCtx.stroke();
  }

  // Draw Fixed Pin/Roller Nodal Supports
  const nnx = nelx + 1;
  const nny = nely + 1;
  overlayCtx.fillStyle = '#f59e0b';
  for (let ny = 0; ny < nny; ny++) {
    for (let nx = 0; nx < nnx; nx++) {
      const n = ny * nnx + nx;
      if (fixedDof[2 * n] || fixedDof[2 * n + 1]) {
        const px = nx * sx;
        const py = ny * sy;
        overlayCtx.beginPath();
        overlayCtx.arc(px, py, 3.2, 0, Math.PI * 2);
        overlayCtx.fill();
      }
      const fx = forces[2 * n];
      const fy = forces[2 * n + 1];
      if (Math.hypot(fx, fy) > 0.05) {
        const px = nx * sx;
        const py = ny * sy;
        drawArrow(
          overlayCtx,
          px - fx * 26,
          py - fy * 26,
          px,
          py,
          '#fb7185',
          'F'
        );
      }
    }
  }
}

// --- Real-Time Dual-Trace Oscilloscope Chart ---
function renderTelemetryChart() {
  const canvas = el.telemetryChart;
  const ctx = canvas.getContext('2d');
  const w = canvas.width;
  const h = canvas.height;

  ctx.fillStyle = '#080c14';
  ctx.fillRect(0, 0, w, h);

  // Grid lines
  ctx.strokeStyle = '#162033';
  ctx.lineWidth = 1;
  ctx.beginPath();
  for (let k = 1; k < 4; k++) {
    const y = (h * k) / 4;
    ctx.moveTo(0, y);
    ctx.lineTo(w, y);
  }
  ctx.stroke();

  const series = state.mode === 'cfd' ? state.cfdHistory : state.feaHistory;
  if (series.length < 2) return;

  const plotLine = (getter, color, minV, maxV) => {
    const span = Math.max(1e-4, maxV - minV);
    ctx.strokeStyle = color;
    ctx.lineWidth = 1.8;
    ctx.beginPath();
    for (let i = 0; i < series.length; i++) {
      const x = (i / (series.length - 1)) * (w - 16) + 8;
      const norm = (getter(series[i]) - minV) / span;
      const y = h - 12 - Math.max(0, Math.min(1, norm)) * (h - 24);
      if (i === 0) ctx.moveTo(x, y);
      else ctx.lineTo(x, y);
    }
    ctx.stroke();
  };

  if (state.mode === 'cfd') {
    let minC = Infinity, maxC = -Infinity;
    for (const pt of series) {
      minC = Math.min(minC, pt.cl, pt.cd);
      maxC = Math.max(maxC, pt.cl, pt.cd);
    }
    const pad = Math.max(0.15, (maxC - minC) * 0.15);
    plotLine((d) => d.cl, '#22d3ee', minC - pad, maxC + pad);
    plotLine((d) => d.cd, '#f59e0b', minC - pad, maxC + pad);
  } else {
    let minJ = Infinity, maxJ = -Infinity;
    for (const pt of series) {
      minJ = Math.min(minJ, pt.compliance);
      maxJ = Math.max(maxJ, pt.compliance);
    }
    plotLine((d) => d.compliance, '#22d3ee', minJ * 0.92, maxJ * 1.05);
    plotLine((d) => d.maxChange, '#34d399', 0, 0.25);
  }
}

// --- KPI & Status Updates ---
function updateCFDKPIs(t) {
  el.kpi1Val.textContent = t.cl.toFixed(3);
  el.kpi2Val.textContent = t.cd.toFixed(3);
  el.kpi3Val.textContent = t.ldRatio.toFixed(2);
  el.kpi4Val.textContent = t.reynolds.toLocaleString();
  el.kpi5Val.textContent = `${t.maxTemp.toFixed(1)}°C / ${t.nusseltFlux.toFixed(0)}`;
  el.kpi6Val.textContent = t.rmsDivergence.toFixed(3);
  el.stepCounter.textContent = `Step ${t.stepCount} (${t.simTime}s)`;

  state.cfdHistory.push({ cl: t.cl, cd: t.cd, avgTemp: t.avgTemp });
  if (state.cfdHistory.length > 140) state.cfdHistory.shift();
  renderTelemetryChart();
  updateAudioTelemetry();
}

function updateFEAKPIs(m, nelx, nely, converged) {
  el.kpi1Val.textContent = m.compliance.toFixed(2);
  el.kpi2Val.textContent = `${(m.volfrac * 100).toFixed(1)}%`;
  el.kpi3Val.textContent = m.maxChange.toFixed(4);
  el.kpi4Val.textContent = `${m.cgIters} iters`;
  el.kpi5Val.textContent = m.maxVonMises.toFixed(3);
  el.kpi6Val.textContent = converged ? 'CONVERGED' : `${2 * (nelx + 1) * (nely + 1)} DOFs`;
  el.stepCounter.textContent = `SIMP Iter ${m.iteration}`;

  state.feaHistory.push({ compliance: m.compliance, maxChange: m.maxChange });
  if (state.feaHistory.length > 120) state.feaHistory.shift();
  renderTelemetryChart();
  updateAudioTelemetry();
}

// --- Animation Loop (60 FPS) ---
let frameCount = 0;
let lastFpsTick = performance.now();

function rafLoop(now) {
  frameCount++;
  if (now - lastFpsTick >= 500) {
    const fps = Math.round((frameCount * 1000) / (now - lastFpsTick));
    el.fpsCounter.textContent = `${fps} FPS`;
    frameCount = 0;
    lastFpsTick = now;
  }

  if (state.mode === 'cfd') renderCFD();
  else renderFEA();

  requestAnimationFrame(rafLoop);
}

// --- Canvas Pointer Interaction & Crosshair Probe ---
function pointerToGrid(ev) {
  const rect = el.overlayCanvas.getBoundingClientRect();
  const nx = state.mode === 'cfd' ? (state.cfdFrame?.nx || 200) : (state.feaFrame?.nelx || 76);
  const ny = state.mode === 'cfd' ? (state.cfdFrame?.ny || 100) : (state.feaFrame?.nely || 38);
  const gx = ((ev.clientX - rect.left) / rect.width) * nx;
  const gy = ((ev.clientY - rect.top) / rect.height) * ny;
  return { gx, gy, localX: ev.clientX - rect.left, localY: ev.clientY - rect.top, nx, ny };
}

function applyPaintAtPointer(ev) {
  const { gx, gy } = pointerToGrid(ev);
  if (state.mode === 'cfd') {
    worker.postMessage({
      type: 'paintCFD',
      x: gx,
      y: gy,
      radius: state.brushRadius,
      tool: state.cfdTool,
    });
  } else {
    worker.postMessage({
      type: 'paintFEA',
      x: gx,
      y: gy,
      radius: Math.max(1.8, state.brushRadius * 0.55),
      tool: state.feaTool,
    });
  }
}

function updateProbeHud(ev) {
  const { gx, gy, nx, ny } = pointerToGrid(ev);
  const stageRect = el.canvasStage.getBoundingClientRect();
  const i = Math.max(0, Math.min(nx - 1, Math.floor(gx)));
  const j = Math.max(0, Math.min(ny - 1, Math.floor(gy)));
  const c = j * nx + i;

  let html = '';
  if (state.mode === 'cfd' && state.cfdFrame) {
    const f = state.cfdFrame;
    html = `[${i}, ${j}] |U|=${f.speed[c].toFixed(2)} m/s | T=${f.temp[c].toFixed(1)}°C | P=${f.p[c].toFixed(2)} Pa | ω=${f.curl[c].toFixed(1)}`;
  } else if (state.mode === 'fea' && state.feaFrame) {
    const f = state.feaFrame;
    html = `Elem [${i}, ${j}] ρ=${f.rho[c].toFixed(3)} | σ_VM=${f.vonMises[c].toFixed(3)} | SE=${f.strainEnergy[c].toFixed(4)}`;
  } else {
    return;
  }

  el.probeHud.textContent = html;
  el.probeHud.classList.remove('hidden');
  const left = Math.min(stageRect.width - 330, Math.max(12, ev.clientX - stageRect.left + 14));
  const top = Math.max(12, ev.clientY - stageRect.top - 34);
  el.probeHud.style.left = `${left}px`;
  el.probeHud.style.top = `${top}px`;
}

el.overlayCanvas.addEventListener('pointerdown', (ev) => {
  state.pointer.down = true;
  el.overlayCanvas.setPointerCapture(ev.pointerId);
  applyPaintAtPointer(ev);
});

el.overlayCanvas.addEventListener('pointermove', (ev) => {
  const { gx, gy } = pointerToGrid(ev);
  state.pointer.active = true;
  state.pointer.gx = gx;
  state.pointer.gy = gy;
  updateProbeHud(ev);
  if (state.pointer.down) {
    applyPaintAtPointer(ev);
  }
});

el.overlayCanvas.addEventListener('pointerup', () => {
  state.pointer.down = false;
});

el.overlayCanvas.addEventListener('pointerleave', () => {
  state.pointer.active = false;
  state.pointer.down = false;
  el.probeHud.classList.add('hidden');
});

// --- UI Mode & Preset Wiring ---
function switchUIMode(mode) {
  state.mode = mode;
  el.btnModeCFD.classList.toggle('active', mode === 'cfd');
  el.btnModeFEA.classList.toggle('active', mode === 'fea');
  el.cfdControls.classList.toggle('hidden', mode !== 'cfd');
  el.feaControls.classList.toggle('hidden', mode !== 'fea');
  el.cfdViewTabs.classList.toggle('hidden', mode !== 'cfd');
  el.feaViewTabs.classList.toggle('hidden', mode !== 'fea');
  el.cfdOverlayToggles.classList.toggle('hidden', mode !== 'cfd');

  if (mode === 'cfd') {
    el.meshInfo.textContent = 'MAC Grid 200×100';
    el.telemetryTitle.textContent = '气动与热流实时遥测';
    el.kpi1Label.textContent = '升力系数 C_L';
    el.kpi2Label.textContent = '阻力系数 C_D';
    el.kpi3Label.textContent = '升阻比 L/D';
    el.kpi4Label.textContent = '雷诺数 Re';
    el.kpi5Label.textContent = '峰值温度 / 换热 Φ';
    el.kpi6Label.textContent = '散度残差 ||∇·u||';
    el.chartTitle.textContent = '实时气动响应示波器';
    el.chartLegend.textContent = 'CL (青) / CD (橙)';
  } else {
    el.meshInfo.textContent = 'Q4 FEA Mesh 76×38';
    el.telemetryTitle.textContent = 'SIMP 拓扑寻优与应力遥测';
    el.kpi1Label.textContent = '结构总柔度 J (Compliance)';
    el.kpi2Label.textContent = '实时体积分数 VF';
    el.kpi3Label.textContent = '最大密度变化 max|Δρ|';
    el.kpi4Label.textContent = 'PCG 线性收敛步数';
    el.kpi5Label.textContent = '峰值 Von Mises 应力';
    el.kpi6Label.textContent = '有限元求解状态';
    el.chartTitle.textContent = 'SIMP 柔度收敛曲线';
    el.chartLegend.textContent = '柔度 J (青) / Δρ (绿)';
  }
  drawColorbar();
  renderTelemetryChart();
}

function setCFDView(view) {
  state.cfdView = view;
  document.querySelectorAll('#cfdViewTabs .view-pill').forEach((b) => {
    b.classList.toggle('active', b.dataset.view === view);
  });
  drawColorbar();
}

function renderPresetCatalog() {
  el.presetList.innerHTML = '';
  for (const item of PRESET_CATALOG) {
    const btn = document.createElement('div');
    btn.className = `preset-item ${item.id === state.presetId ? 'active' : ''}`;
    btn.innerHTML = `
      <div class="preset-top">
        <span class="preset-title">${item.title}</span>
        <span class="preset-badge">${item.badge}</span>
      </div>
      <div class="preset-sub">${item.subtitle}</div>
    `;
    btn.addEventListener('click', () => {
      state.presetId = item.id;
      state.cfdHistory = [];
      state.feaHistory = [];
      switchUIMode(item.mode);
      if (item.mode === 'cfd' && item.defaultView) setCFDView(item.defaultView);
      renderPresetCatalog();
      worker.postMessage({ type: 'loadPreset', presetId: item.id, mode: item.mode });
    });
    el.presetList.appendChild(btn);
  }
}

// Mode buttons
el.btnModeCFD.addEventListener('click', () => {
  switchUIMode('cfd');
  worker.postMessage({ type: 'setMode', mode: 'cfd' });
});
el.btnModeFEA.addEventListener('click', () => {
  switchUIMode('fea');
  worker.postMessage({ type: 'setMode', mode: 'fea' });
});

// Play / Pause / Step / Reset
function toggleRunning(next) {
  state.running = typeof next === 'boolean' ? next : !state.running;
  el.playIcon.textContent = state.running ? '⏸' : '▶';
  el.playLabel.textContent = state.running ? '运行中' : '已暂停';
  worker.postMessage({ type: 'setRunning', running: state.running });
  updateAudioTelemetry();
}

el.btnPlayPause.addEventListener('click', () => toggleRunning());
window.addEventListener('keydown', (e) => {
  if (e.code === 'Space' && document.activeElement?.tagName !== 'INPUT') {
    e.preventDefault();
    toggleRunning();
  }
});

document.getElementById('btnStepOnce').addEventListener('click', () => {
  toggleRunning(false);
  worker.postMessage({ type: 'stepOnce' });
});

document.getElementById('btnResetFlow').addEventListener('click', () => {
  state.cfdHistory = [];
  state.feaHistory = [];
  resetParticles();
  worker.postMessage({ type: 'clearFlow' });
});

document.getElementById('btnSound').addEventListener('click', (ev) => {
  initAudio();
  if (audioCtx && audioCtx.state === 'suspended') audioCtx.resume();
  state.soundEnabled = !state.soundEnabled;
  ev.currentTarget.textContent = state.soundEnabled ? '🔊 声学开启' : '🔇 声学遥测';
  updateAudioTelemetry();
});

// View tabs & overlays
document.querySelectorAll('#cfdViewTabs .view-pill').forEach((btn) => {
  btn.addEventListener('click', () => setCFDView(btn.dataset.view));
});
document.querySelectorAll('#feaViewTabs .view-pill').forEach((btn) => {
  btn.addEventListener('click', () => {
    state.feaView = btn.dataset.feaview;
    document.querySelectorAll('#feaViewTabs .view-pill').forEach((b) =>
      b.classList.toggle('active', b === btn)
    );
    drawColorbar();
  });
});

document.getElementById('chkParticles').addEventListener('change', (e) => {
  state.showParticles = e.target.checked;
});
document.getElementById('chkVectors').addEventListener('change', (e) => {
  state.showVectors = e.target.checked;
});
document.getElementById('chkForces').addEventListener('change', (e) => {
  state.showForces = e.target.checked;
});

// Tool selection
document.querySelectorAll('#cfdToolGrid .tool-btn').forEach((btn) => {
  btn.addEventListener('click', () => {
    state.cfdTool = btn.dataset.tool;
    document.querySelectorAll('#cfdToolGrid .tool-btn').forEach((b) =>
      b.classList.toggle('active', b === btn)
    );
  });
});
document.querySelectorAll('#feaToolGrid .tool-btn').forEach((btn) => {
  btn.addEventListener('click', () => {
    state.feaTool = btn.dataset.featool;
    document.querySelectorAll('#feaToolGrid .tool-btn').forEach((b) =>
      b.classList.toggle('active', b === btn)
    );
  });
});

// Sliders
document.getElementById('rngBrush').addEventListener('input', (e) => {
  state.brushRadius = Number(e.target.value);
  document.getElementById('valBrush').textContent = state.brushRadius.toFixed(1);
});

const inpNaca = document.getElementById('inpNaca');
const rngAoA = document.getElementById('rngAoA');
function sendAirfoilUpdate() {
  const aoa = Number(rngAoA.value);
  document.getElementById('valAoA').textContent = `${aoa >= 0 ? '+' : ''}${aoa.toFixed(1)}°`;
  worker.postMessage({
    type: 'updateAirfoil',
    naca: inpNaca.value.replace(/\D/g, '') || '2412',
    aoa,
  });
}
rngAoA.addEventListener('input', sendAirfoilUpdate);
document.getElementById('btnApplyAirfoil').addEventListener('click', sendAirfoilUpdate);

function bindCFDSlider(id, valId, fmt, paramKey) {
  const rng = document.getElementById(id);
  rng.addEventListener('input', () => {
    const v = Number(rng.value);
    document.getElementById(valId).textContent = fmt(v);
    worker.postMessage({ type: 'updateCFDParams', params: { [paramKey]: v } });
    drawColorbar();
  });
}
bindCFDSlider('rngInflow', 'valInflow', (v) => `${v.toFixed(2)} m/s`, 'inflowSpeed');
bindCFDSlider('rngVisc', 'valVisc', (v) => v.toFixed(4), 'viscosity');
bindCFDSlider('rngVort', 'valVort', (v) => v.toFixed(2), 'vorticityConfinement');
bindCFDSlider('rngBuoy', 'valBuoy', (v) => v.toFixed(3), 'buoyancy');
bindCFDSlider('rngHeater', 'valHeater', (v) => `${v} °C`, 'heaterTemp');

function bindFEASlider(id, valId, fmt, paramKey) {
  const rng = document.getElementById(id);
  rng.addEventListener('input', () => {
    const v = Number(rng.value);
    document.getElementById(valId).textContent = fmt(v);
    worker.postMessage({ type: 'updateFEAParams', params: { [paramKey]: v } });
  });
}
bindFEASlider('rngVolfrac', 'valVolfrac', (v) => `${Math.round(v * 100)}%`, 'volfrac');
bindFEASlider('rngPenal', 'valPenal', (v) => v.toFixed(2), 'penal');
bindFEASlider('rngRmin', 'valRmin', (v) => v.toFixed(1), 'rmin');

// Cross-Physics Coupling & CAD Export
document.getElementById('btnSendToCFDThermal').addEventListener('click', () => {
  state.cfdHistory = [];
  worker.postMessage({ type: 'sendTopologyToCFD', asHeater: true });
});
document.getElementById('btnSendToCFDAero').addEventListener('click', () => {
  state.cfdHistory = [];
  worker.postMessage({ type: 'sendTopologyToCFD', asHeater: false });
});
document.getElementById('btnExportDXF').addEventListener('click', () => {
  worker.postMessage({ type: 'requestCADExport', format: 'dxf' });
});
document.getElementById('btnExportSVG').addEventListener('click', () => {
  worker.postMessage({ type: 'requestCADExport', format: 'svg' });
});

function downloadTextFile(filename, content, mime) {
  const blob = new Blob([content], { type: mime });
  const url = URL.createObjectURL(blob);
  const a = document.createElement('a');
  a.href = url;
  a.download = filename;
  a.click();
  URL.revokeObjectURL(url);
}

// --- Dual-Mode Blueprint Repository (Node 24 SQLite <-> Pure Static Browser LocalDB) ---
const LOCAL_STORAGE_KEY = 'aether_forge_projects_v1';
let hasServerBackend = null;

function getLocalProjects() {
  try {
    const raw = localStorage.getItem(LOCAL_STORAGE_KEY);
    if (raw) return JSON.parse(raw);
  } catch {}
  const seeded = [
    {
      id: 2,
      name: '航空带孔悬臂梁 (VF 40% 拓扑基准)',
      mode: 'fea',
      presetId: 'fea-cantilever',
      metrics: { iteration: 45, compliance: 68.4, volfrac: 0.4 },
      payload: { presetId: 'fea-cantilever', params: { volfrac: 0.4, penal: 3.0, rmin: 1.8 } },
    },
    {
      id: 1,
      name: 'NACA-2412 巡航攻角基准 (AoA 8°)',
      mode: 'cfd',
      presetId: 'naca-airfoil',
      metrics: { cl: 0.842, cd: 0.148, ldRatio: 5.689, reynolds: 1680 },
      payload: { presetId: 'naca-airfoil', airfoil: { naca: '2412', aoa: 8, inflowSpeed: 2.5 } },
    },
  ];
  try {
    localStorage.setItem(LOCAL_STORAGE_KEY, JSON.stringify(seeded));
  } catch {}
  return seeded;
}

function setLocalProjects(list) {
  try {
    localStorage.setItem(LOCAL_STORAGE_KEY, JSON.stringify(list.slice(0, 30)));
  } catch {}
}

async function detectBackend() {
  if (hasServerBackend !== null) return hasServerBackend;
  try {
    const res = await fetch('./api/health', { cache: 'no-store' });
    const ct = res.headers.get('content-type') || '';
    if (res.ok && ct.includes('application/json')) {
      const data = await res.json();
      if (data && data.ok) {
        hasServerBackend = true;
        el.runtimeBadge.textContent = `${data.nodeVersion} · SQLite`;
        return true;
      }
    }
  } catch {}
  hasServerBackend = false;
  el.runtimeBadge.textContent = 'WebWorker · LocalDB';
  return false;
}

async function loadProjects() {
  const useServer = await detectBackend();
  let projects = [];

  if (useServer) {
    try {
      const projRes = await fetch('./api/projects');
      const data = await projRes.json();
      projects = data.projects || [];
    } catch {
      projects = getLocalProjects();
    }
  } else {
    projects = getLocalProjects();
  }

  el.projectCountBadge.textContent = `${projects.length} 存档`;
  el.projectList.innerHTML = '';

  for (const p of projects) {
    const card = document.createElement('div');
    card.className = 'project-card';
    const metaText =
      p.mode === 'cfd'
        ? `CFD · CL=${p.metrics?.cl ?? 0} · L/D=${p.metrics?.ldRatio ?? 0}`
        : `FEA · Iter ${p.metrics?.iteration ?? 0} · J=${p.metrics?.compliance ?? 0}`;

    card.innerHTML = `
      <div class="project-info">
        <div class="project-name">[${p.mode.toUpperCase()}] ${escapeHtml(p.name)}</div>
        <div class="project-meta">${metaText}</div>
      </div>
      <button class="del-btn" title="删除存档">✕</button>
    `;

    card.querySelector('.project-info').addEventListener('click', async () => {
      let project = p;
      if (useServer) {
        const res = await fetch(`./api/projects/${p.id}`);
        const data = await res.json();
        project = data.project;
      }
      if (project) {
        switchUIMode(project.mode);
        worker.postMessage({
          type: 'importBlueprint',
          mode: project.mode,
          payload: project.payload,
        });
        showToast(`已加载工程方案: ${project.name}`);
      }
    });

    card.querySelector('.del-btn').addEventListener('click', async () => {
      if (useServer) {
        await fetch(`./api/projects/${p.id}`, { method: 'DELETE' });
      } else {
        const next = getLocalProjects().filter((item) => item.id !== p.id);
        setLocalProjects(next);
      }
      loadProjects();
    });

    el.projectList.appendChild(card);
  }
}

function escapeHtml(s) {
  return String(s).replace(/[&<>"']/g, (c) => ({
    '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;',
  }[c]));
}

document.getElementById('btnSaveProject').addEventListener('click', () => {
  worker.postMessage({ type: 'exportBlueprint' });
});

async function persistBlueprintToServer(exported) {
  const defaultName =
    state.mode === 'cfd'
      ? `CFD 风洞方案 (${state.presetId})`
      : `SIMP 拓扑结构 (Iter ${exported.metrics?.iteration ?? 0})`;
  const name = el.inpProjectName.value.trim() || defaultName;
  const useServer = await detectBackend();

  if (useServer) {
    const res = await fetch('./api/projects', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({
        name,
        mode: exported.mode,
        presetId: exported.presetId,
        summary: `Saved from AetherForge Studio`,
        metrics: exported.metrics,
        payload: exported.payload,
      }),
    });
    if (res.ok) {
      el.inpProjectName.value = '';
      showToast(`已持久化至 SQLite 数据库: ${name}`);
      loadProjects();
    }
  } else {
    const list = getLocalProjects();
    list.unshift({
      id: Date.now(),
      name,
      mode: exported.mode,
      presetId: exported.presetId,
      metrics: exported.metrics,
      payload: exported.payload,
    });
    setLocalProjects(list);
    el.inpProjectName.value = '';
    showToast(`已保存至浏览器本地存档库: ${name}`);
    loadProjects();
  }
}

// --- Headless Airfoil Polar Sweep Modal ---
const polarModal = document.getElementById('polarModal');
document.getElementById('btnPolarModal').addEventListener('click', () => {
  document.getElementById('sweepNaca').value = inpNaca.value || '2412';
  polarModal.classList.remove('hidden');
});
document.getElementById('btnCloseModal').addEventListener('click', () => {
  polarModal.classList.add('hidden');
});

document.getElementById('btnRunSweep').addEventListener('click', async (ev) => {
  const btn = ev.currentTarget;
  const statusEl = document.getElementById('sweepStatus');
  const naca = document.getElementById('sweepNaca').value.trim() || '2412';
  const inflowSpeed = Number(document.getElementById('sweepSpeed').value || 2.5);
  const angles = [-8, -4, 0, 4, 8, 12, 16];

  btn.disabled = true;
  const useServer = await detectBackend();
  statusEl.textContent = useServer
    ? `正在调用 Node 24 后端并行求解 NACA ${naca} (-8° 至 +16°) 气动极曲线...`
    : `正在浏览器独立 WebWorker 引擎中批处理求解 NACA ${naca} (-8° 至 +16°) 气动极曲线...`;

  try {
    let data = null;
    if (useServer) {
      const res = await fetch('./api/sweep', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ naca, inflowSpeed, angles }),
      });
      data = await res.json();
    } else {
      const workerOut = await new Promise((resolve) => {
        pendingWorkerSweepResolve = resolve;
        worker.postMessage({ type: 'runPolarSweep', naca, inflowSpeed, angles });
      });
      data = { ok: true, elapsedMs: workerOut.elapsedMs, sweep: workerOut.sweep };
    }

    if (data && data.ok) {
      const { sweep, elapsedMs } = data;
      statusEl.textContent = `扫描完成 (耗时 ${elapsedMs} ms) · 最佳巡航迎角 α = ${sweep.bestAoA}° · 峰值升阻比 L/D = ${sweep.bestLD}`;
      renderPolarResults(sweep.results, sweep.bestAoA);
      showToast(`极曲线扫描完成 (最佳迎角 ${sweep.bestAoA}°)`);
    }
  } catch (err) {
    statusEl.textContent = `扫描异常: ${err.message}`;
  } finally {
    btn.disabled = false;
  }
});

function renderPolarResults(results, bestAoA) {
  const tbody = document.getElementById('polarTableBody');
  tbody.innerHTML = '';
  for (const r of results) {
    const tr = document.createElement('tr');
    if (r.aoa === bestAoA) tr.className = 'best-row';
    tr.innerHTML = `
      <td>${r.aoa >= 0 ? '+' : ''}${r.aoa}°</td>
      <td>${r.cl.toFixed(3)}</td>
      <td>${r.cd.toFixed(3)}</td>
      <td>${r.ld.toFixed(2)}</td>
    `;
    tbody.appendChild(tr);
  }

  // Plot CL(alpha) and L/D(alpha) on polarChartCanvas
  const canvas = document.getElementById('polarChartCanvas');
  const ctx = canvas.getContext('2d');
  const w = canvas.width;
  const h = canvas.height;
  ctx.fillStyle = '#080c14';
  ctx.fillRect(0, 0, w, h);

  const padL = 42, padR = 20, padT = 22, padB = 30;
  const pw = w - padL - padR;
  const ph = h - padT - padB;

  ctx.strokeStyle = '#1e2b42';
  ctx.beginPath();
  ctx.moveTo(padL, padT);
  ctx.lineTo(padL, padT + ph);
  ctx.lineTo(padL + pw, padT + ph);
  ctx.stroke();

  if (!results.length) return;
  let minCL = Infinity, maxCL = -Infinity, minLD = Infinity, maxLD = -Infinity;
  for (const r of results) {
    minCL = Math.min(minCL, r.cl);
    maxCL = Math.max(maxCL, r.cl);
    minLD = Math.min(minLD, r.ld);
    maxLD = Math.max(maxLD, r.ld);
  }

  const drawCurve = (key, minV, maxV, color) => {
    const span = Math.max(0.1, maxV - minV);
    ctx.strokeStyle = color;
    ctx.fillStyle = color;
    ctx.lineWidth = 2.2;
    ctx.beginPath();
    results.forEach((r, idx) => {
      const x = padL + (idx / Math.max(1, results.length - 1)) * pw;
      const y = padT + ph - ((r[key] - minV) / span) * ph;
      if (idx === 0) ctx.moveTo(x, y);
      else ctx.lineTo(x, y);
    });
    ctx.stroke();

    results.forEach((r, idx) => {
      const x = padL + (idx / Math.max(1, results.length - 1)) * pw;
      const y = padT + ph - ((r[key] - minV) / span) * ph;
      ctx.beginPath();
      ctx.arc(x, y, 3.5, 0, Math.PI * 2);
      ctx.fill();
      if (key === 'cl') {
        ctx.fillStyle = '#8b9bb4';
        ctx.font = '11px Consolas, monospace';
        ctx.fillText(`${r.aoa}°`, x - 10, padT + ph + 18);
        ctx.fillStyle = color;
      }
    });
  };

  drawCurve('cl', minCL - 0.15, maxCL + 0.15, '#22d3ee');
  drawCurve('ld', minLD - 0.5, maxLD + 0.5, '#34d399');

  ctx.font = '600 11px Consolas, monospace';
  ctx.fillStyle = '#22d3ee';
  ctx.fillText('● 升力系数 CL(α)', padL + 10, padT + 10);
  ctx.fillStyle = '#34d399';
  ctx.fillText('● 升阻比 L/D(α)', padL + 150, padT + 10);
}

// --- Boot ---
renderPresetCatalog();
resizeStage();
loadProjects();
requestAnimationFrame(rafLoop);
