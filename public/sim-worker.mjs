/**
 * AetherForge Dedicated Physics Web Worker
 * Runs Staggered-MAC Navier-Stokes Thermal CFD (200x100) and Q4 Matrix-Free PCG SIMP FEA (80x40)
 * off the main UI thread so canvas visualization and controls stay locked at 60 FPS.
 */

import {
  CFDSolver,
  CELL_FLUID,
  CELL_SOLID,
  CELL_HEATER,
  CELL_COOLER,
  CELL_JET,
  generateNacaAirfoilPolygon,
  runAirfoilPolarSweep,
} from './core/cfd.mjs';
import {
  TopologyOptimizer,
  PASSIVE_FREE,
  PASSIVE_SOLID,
  PASSIVE_VOID,
} from './core/fea.mjs';
import { applyCFDPreset, applyFEAPreset } from './core/presets.mjs';

const CFD_NX = 200;
const CFD_NY = 100;
const FEA_NX = 76;
const FEA_NY = 38;

const cfd = new CFDSolver(CFD_NX, CFD_NY);
const fea = new TopologyOptimizer(FEA_NX, FEA_NY);

let activeMode = 'cfd'; // 'cfd' | 'fea'
let activePreset = 'naca-airfoil';
let running = true;
let substepsPerTick = 2;
let currentAirfoil = { naca: '2412', aoa: 9 };
let feaConverged = false;

applyCFDPreset(cfd, 'naca-airfoil', currentAirfoil);
applyFEAPreset(fea, 'fea-cantilever');

function emitCFDFrame() {
  const telemetry = cfd.computeTelemetry();
  self.postMessage({
    type: 'cfdFrame',
    nx: cfd.nx,
    ny: cfd.ny,
    speed: new Float32Array(cfd.speed),
    temp: new Float32Array(cfd.temp),
    curl: new Float32Array(cfd.curl),
    p: new Float32Array(cfd.p),
    smoke: new Float32Array(cfd.smoke),
    cellType: new Uint8Array(cfd.cellType),
    u: new Float32Array(cfd.u),
    v: new Float32Array(cfd.v),
    params: { ...cfd.params },
    telemetry,
  });
}

function emitFEAFrame(metricsOverride = null) {
  const contours = fea.extractIsoContourSegments(0.46, 1.0);
  const metrics =
    metricsOverride ||
    fea.history[fea.history.length - 1] || {
      iteration: fea.iteration,
      compliance: fea.compliance,
      volfrac: fea.params.volfrac,
      maxChange: fea.maxChange,
      maxVonMises: 0,
      cgIters: fea.lastCgIters,
    };

  self.postMessage({
    type: 'feaFrame',
    nelx: fea.nelx,
    nely: fea.nely,
    rho: new Float32Array(fea.rho),
    vonMises: new Float32Array(fea.vonMises),
    strainEnergy: new Float32Array(fea.strainEnergy),
    passive: new Uint8Array(fea.passive),
    fixedDof: new Uint8Array(fea.fixedDof),
    forces: new Float32Array(fea.forces),
    contours,
    params: { ...fea.params },
    converged: feaConverged,
    metrics,
  });
}

function stepLoop() {
  if (running) {
    if (activeMode === 'cfd') {
      for (let s = 0; s < substepsPerTick; s++) {
        cfd.step(0.0075);
      }
      emitCFDFrame();
    } else if (activeMode === 'fea') {
      if (!feaConverged && fea.iteration < 120) {
        const m = fea.step();
        if (fea.iteration > 18 && m.maxChange < 0.012) {
          feaConverged = true;
        }
        emitFEAFrame(m);
      }
    }
  }
}

setInterval(stepLoop, 28); // ~35 worker physics packets/sec, interpolated smoothly at 60fps on main canvas

self.onmessage = (ev) => {
  const msg = ev.data || {};

  switch (msg.type) {
    case 'setRunning': {
      running = Boolean(msg.running);
      break;
    }

    case 'stepOnce': {
      if (activeMode === 'cfd') {
        cfd.step(0.0075);
        emitCFDFrame();
      } else {
        feaConverged = false;
        const m = fea.step();
        emitFEAFrame(m);
      }
      break;
    }

    case 'setMode': {
      activeMode = msg.mode === 'fea' ? 'fea' : 'cfd';
      if (activeMode === 'cfd') emitCFDFrame();
      else emitFEAFrame();
      break;
    }

    case 'loadPreset': {
      activePreset = msg.presetId;
      if (msg.mode === 'fea' || String(msg.presetId).startsWith('fea-')) {
        activeMode = 'fea';
        feaConverged = false;
        applyFEAPreset(fea, msg.presetId);
        const m = fea.step();
        emitFEAFrame(m);
      } else {
        activeMode = 'cfd';
        if (msg.airfoil) currentAirfoil = { ...currentAirfoil, ...msg.airfoil };
        applyCFDPreset(cfd, msg.presetId, currentAirfoil);
        cfd.step(0.0075);
        emitCFDFrame();
      }
      break;
    }

    case 'updateCFDParams': {
      Object.assign(cfd.params, msg.params || {});
      if (typeof msg.substeps === 'number') {
        substepsPerTick = Math.max(1, Math.min(5, msg.substeps));
      }
      cfd.syncFluidMask();
      if (!running) emitCFDFrame();
      break;
    }

    case 'updateAirfoil': {
      currentAirfoil = {
        naca: String(msg.naca || currentAirfoil.naca || '2412').padStart(4, '0').slice(0, 4),
        aoa: Number(msg.aoa ?? currentAirfoil.aoa ?? 8),
      };
      activeMode = 'cfd';
      activePreset = 'naca-airfoil';
      // Smoothly update airfoil obstacle while preserving wake context or clean reset
      cfd.cellType.fill(CELL_FLUID);
      const poly = generateNacaAirfoilPolygon(
        currentAirfoil.naca,
        Math.floor(cfd.nx * 0.27),
        Math.floor(cfd.nx * 0.33),
        Math.floor(cfd.ny * 0.50),
        currentAirfoil.aoa
      );
      cfd.paintPolygon(poly, msg.heated ? CELL_HEATER : CELL_SOLID);
      if (!running) emitCFDFrame();
      break;
    }

    case 'paintCFD': {
      const { x, y, radius, tool } = msg;
      const map = {
        wall: CELL_SOLID,
        heater: CELL_HEATER,
        cooler: CELL_COOLER,
        jet: CELL_JET,
        erase: CELL_FLUID,
      };
      const cellKind = map[tool] ?? CELL_SOLID;
      cfd.paintCircle(x, y, radius || 3.5, cellKind, {
        jetU: cfd.params.inflowSpeed * 1.7,
        jetV: 0,
        jetTemp: cfd.params.heaterTemp,
      });
      if (!running) emitCFDFrame();
      break;
    }

    case 'clearFlow': {
      if (activeMode === 'cfd') {
        cfd.clearFlowKeepGeometry();
        emitCFDFrame();
      } else {
        feaConverged = false;
        fea.resetDensities();
        const m = fea.step();
        emitFEAFrame(m);
      }
      break;
    }

    case 'updateFEAParams': {
      Object.assign(fea.params, msg.params || {});
      fea.precomputeFilter();
      feaConverged = false;
      if (!running) {
        const m = fea.step();
        emitFEAFrame(m);
      }
      break;
    }

    case 'paintFEA': {
      const { x, y, radius, tool } = msg;
      const nx = Math.round(x);
      const ny = Math.round(y);
      if (tool === 'void') {
        fea.paintPassiveCircle(x, y, radius || 2.5, PASSIVE_VOID);
      } else if (tool === 'solid') {
        fea.paintPassiveCircle(x, y, radius || 2.5, PASSIVE_SOLID);
      } else if (tool === 'free') {
        fea.paintPassiveCircle(x, y, radius || 2.5, PASSIVE_FREE);
      } else if (tool === 'support') {
        fea.setSupport(nx, ny, true, true);
      } else if (tool === 'loadDown') {
        fea.addLoad(nx, ny, 0, 0.85);
      } else if (tool === 'loadUp') {
        fea.addLoad(nx, ny, 0, -0.85);
      }
      feaConverged = false;
      if (!running) emitFEAFrame();
      break;
    }

    case 'sendTopologyToCFD': {
      const asHeater = msg.asHeater !== false;
      cfd.params.windTunnelMode = true;
      cfd.params.topBottomWalls = true;
      cfd.params.inflowSpeed = 2.35;
      cfd.params.heaterTemp = 90.0;
      cfd.params.ambientTemp = 20.0;
      cfd.params.buoyancy = asHeater ? 0.035 : 0.0;
      cfd.params.vorticityConfinement = 0.28;
      cfd.resetFields();
      cfd.importDensityMask(fea.rho, fea.nelx, fea.nely, {
        threshold: 0.45,
        cellType: asHeater ? CELL_HEATER : CELL_SOLID,
      });
      activeMode = 'cfd';
      running = true;
      cfd.step(0.0075);
      emitCFDFrame();
      self.postMessage({
        type: 'switchedToCFDFromTopology',
        asHeater,
      });
      break;
    }

    case 'exportBlueprint': {
      if (activeMode === 'cfd') {
        self.postMessage({
          type: 'blueprintExported',
          mode: 'cfd',
          presetId: activePreset,
          metrics: cfd.computeTelemetry(),
          payload: {
            presetId: activePreset,
            airfoil: currentAirfoil,
            blueprint: cfd.exportBlueprint(),
          },
        });
      } else {
        self.postMessage({
          type: 'blueprintExported',
          mode: 'fea',
          presetId: activePreset,
          metrics: fea.history[fea.history.length - 1] || {
            iteration: fea.iteration,
            compliance: fea.compliance,
            volfrac: fea.params.volfrac,
          },
          payload: {
            presetId: activePreset,
            nelx: fea.nelx,
            nely: fea.nely,
            params: { ...fea.params },
            rho: Array.from(fea.rho),
            passive: Array.from(fea.passive),
            fixedDof: Array.from(fea.fixedDof),
            forces: Array.from(fea.forces),
          },
        });
      }
      break;
    }

    case 'importBlueprint': {
      const { mode, payload } = msg;
      if (mode === 'cfd') {
        activeMode = 'cfd';
        if (payload.blueprint && payload.blueprint.cellType) {
          cfd.importBlueprint(payload.blueprint);
        } else if (payload.presetId) {
          if (payload.airfoil) currentAirfoil = { ...currentAirfoil, ...payload.airfoil };
          applyCFDPreset(cfd, payload.presetId, currentAirfoil);
        }
        cfd.step(0.0075);
        emitCFDFrame();
      } else {
        activeMode = 'fea';
        if (payload.presetId) applyFEAPreset(fea, payload.presetId);
        if (payload.params) Object.assign(fea.params, payload.params);
        if (payload.rho && payload.rho.length === fea.rho.length) {
          fea.rho.set(payload.rho);
          if (payload.passive) fea.passive.set(payload.passive);
          if (payload.fixedDof) fea.fixedDof.set(payload.fixedDof);
          if (payload.forces) fea.forces.set(payload.forces);
        }
        feaConverged = false;
        const m = fea.step();
        emitFEAFrame(m);
      }
      break;
    }

    case 'requestCADExport': {
      const format = msg.format || 'dxf';
      const content =
        format === 'svg' ? fea.exportSVG(0.46, 12) : fea.exportDXF(0.46, 10.0);
      self.postMessage({
        type: 'cadExportReady',
        format,
        filename: `aether-forge-topology-iter${fea.iteration}.${format}`,
        content,
      });
      break;
    }

    case 'runPolarSweep': {
      const naca = String(msg.naca || '2412').replace(/\D/g, '').padStart(4, '0').slice(0, 4);
      const inflowSpeed = Math.max(0.5, Math.min(8.0, Number(msg.inflowSpeed ?? 2.5)));
      const angles =
        Array.isArray(msg.angles) && msg.angles.length > 0
          ? msg.angles.map(Number)
          : [-8, -4, 0, 4, 8, 12, 16];
      const t0 = performance.now();
      const sweepOut = runAirfoilPolarSweep({
        naca,
        angles,
        inflowSpeed,
        nx: 120,
        ny: 60,
        stepsPerAngle: 90,
      });
      let best = sweepOut.results[0] || { aoa: 0, ld: 0 };
      for (const item of sweepOut.results) {
        if (item.ld > best.ld) best = item;
      }
      const elapsedMs = Math.round(performance.now() - t0);
      self.postMessage({
        type: 'polarSweepDone',
        elapsedMs,
        sweep: {
          naca,
          inflowSpeed,
          bestAoA: best.aoa,
          bestLD: best.ld,
          results: sweepOut.results,
        },
      });
      break;
    }
  }
};
