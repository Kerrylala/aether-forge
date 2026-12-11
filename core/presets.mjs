/**
 * AetherForge — Curated Aerospace, HVAC/Cleanroom, Thermal & Structural FEA Presets
 */

import {
  CELL_FLUID,
  CELL_SOLID,
  CELL_HEATER,
  CELL_COOLER,
  CELL_JET,
  generateNacaAirfoilPolygon,
} from './cfd.mjs';
import { PASSIVE_FREE, PASSIVE_SOLID, PASSIVE_VOID } from './fea.mjs';

export const PRESET_CATALOG = [
  {
    id: 'naca-airfoil',
    mode: 'cfd',
    title: 'NACA 2412 翼型气动风洞',
    subtitle: '亚音速升阻比、驻点高压与尾迹涡脱落分析',
    defaultView: 'velocity',
    badge: 'AERODYNAMICS',
  },
  {
    id: 'pinfin-heatsink',
    mode: 'cfd',
    title: '芯片交错针肋散热器',
    subtitle: '强迫对流共轭传热、热边界层剥离与散热通量',
    defaultView: 'thermal',
    badge: 'THERMAL CHT',
  },
  {
    id: 'cleanroom-hvac',
    mode: 'cfd',
    title: '医疗洁净室新风与排热气流',
    subtitle: '顶部冷风FFU送风口、设备热浮力羽流与底部回风道',
    defaultView: 'thermal',
    badge: 'HVAC / CLEANROOM',
  },
  {
    id: 'karman-vortex',
    mode: 'cfd',
    title: '卡门涡街双圆柱干涉流',
    subtitle: '钝体绕流周期性反相涡脱落与尾流共振',
    defaultView: 'vorticity',
    badge: 'VORTEX DYNAMICS',
  },
  {
    id: 'fea-cantilever',
    mode: 'fea',
    title: '航空带孔悬臂支架拓扑优化',
    subtitle: 'SIMP 变密度法 + 安装孔避让约束 → 可一键送入风洞',
    defaultView: 'topology',
    badge: 'SIMP FEA',
  },
  {
    id: 'fea-mbb-bridge',
    mode: 'fea',
    title: '大跨度 MBB 拱桥结构寻优',
    subtitle: '经典对称简支边界下最小柔度传力路径演化',
    defaultView: 'topology',
    badge: 'STRUCTURAL',
  },
  {
    id: 'fea-bifurcated',
    mode: 'fea',
    title: '双载荷分叉翼肋支撑臂',
    subtitle: '上下双向气动载荷耦合下的仿生分叉拓扑构型',
    defaultView: 'topology',
    badge: 'BIONIC DESIGN',
  },
];

export function applyCFDPreset(solver, presetId, customAirfoil = null) {
  const { nx, ny } = solver;

  // Reset defaults first
  Object.assign(solver.params, {
    inflowSpeed: 2.3,
    viscosity: 0.00075,
    thermalDiffusivity: 0.0018,
    buoyancy: 0.04,
    vorticityConfinement: 0.28,
    ambientTemp: 22.0,
    heaterTemp: 88.0,
    coolerTemp: 8.0,
    windTunnelMode: true,
    topBottomWalls: true,
  });
  solver.resetFields();

  if (presetId === 'naca-airfoil') {
    const code = customAirfoil?.naca ?? '2412';
    const aoa = customAirfoil?.aoa ?? 9;
    solver.params.inflowSpeed = customAirfoil?.inflowSpeed ?? 2.5;
    solver.params.vorticityConfinement = 0.24;
    solver.params.buoyancy = 0.0;

    solver.resetFields();
    const poly = generateNacaAirfoilPolygon(
      code,
      Math.floor(nx * 0.27),
      Math.floor(nx * 0.33),
      Math.floor(ny * 0.50),
      aoa
    );
    solver.paintPolygon(poly, CELL_SOLID);
  } else if (presetId === 'pinfin-heatsink') {
    solver.params.inflowSpeed = 2.0;
    solver.params.ambientTemp = 20.0;
    solver.params.heaterTemp = 92.0;
    solver.params.thermalDiffusivity = 0.0028;
    solver.params.buoyancy = 0.035;
    solver.params.vorticityConfinement = 0.25;
    solver.resetFields();

    // Base plate top/bottom duct shrouds
    solver.paintRect(nx * 0.20, ny * 0.14, nx * 0.52, 3, CELL_SOLID);
    solver.paintRect(nx * 0.20, ny * 0.84, nx * 0.52, 3, CELL_SOLID);

    // 4 staggered columns of heated cylindrical pin-fins
    const cols = [0.26, 0.36, 0.46, 0.56];
    const r = Math.max(3.2, ny * 0.045);
    cols.forEach((cxFrac, colIdx) => {
      const rows = colIdx % 2 === 0 ? [0.30, 0.50, 0.70] : [0.40, 0.60];
      for (const cyFrac of rows) {
        solver.paintCircle(nx * cxFrac, ny * cyFrac, r, CELL_HEATER);
      }
    });
  } else if (presetId === 'cleanroom-hvac') {
    solver.params.windTunnelMode = false; // enclosed cleanroom chamber with top supply & low exhaust
    solver.params.topBottomWalls = true;
    solver.params.ambientTemp = 24.0;
    solver.params.heaterTemp = 76.0;
    solver.params.coolerTemp = 12.0;
    solver.params.buoyancy = 0.085;
    solver.params.thermalDiffusivity = 0.0025;
    solver.params.vorticityConfinement = 0.22;
    solver.resetFields();

    // Cleanroom outer walls with bottom-right & bottom-left return exhaust openings
    solver.paintRect(1, 1, nx - 2, 2, CELL_SOLID);
    solver.paintRect(1, ny - 3, nx - 2, 2, CELL_SOLID);
    solver.paintRect(1, 1, 2, ny - 22, CELL_SOLID);
    solver.paintRect(nx - 3, 1, 2, ny - 22, CELL_SOLID);

    // Open return vents at bottom left & bottom right (windTunnelMode=false keeps outer cell solid, so place cooling sinks/absorbers or enable outflow corridor)
    solver.params.windTunnelMode = true;
    solver.params.inflowSpeed = 0.25; // gentle background cross-draft
    solver.resetFields();

    // Left boundary partially walled except lower filtration intake, internal zone baffle
    solver.paintRect(3, 2, 3, ny * 0.72, CELL_SOLID);
    solver.paintRect(nx * 0.52, 2, 3, ny * 0.44, CELL_SOLID);

    // Two ceiling HEPA FFU laminar downward chilled supply diffusers
    solver.paintRect(nx * 0.20, 4, nx * 0.16, 3, CELL_JET, {
      jetU: 0.15,
      jetV: 1.95,
      jetTemp: 13.0,
    });
    solver.paintRect(nx * 0.64, 4, nx * 0.16, 3, CELL_JET, {
      jetU: 0.1,
      jetV: 1.85,
      jetTemp: 13.0,
    });

    // Medical / Semiconductor processing heat equipment blocks + cold water coil
    solver.paintRect(nx * 0.23, ny * 0.70, nx * 0.14, ny * 0.14, CELL_HEATER);
    solver.paintRect(nx * 0.65, ny * 0.66, nx * 0.12, ny * 0.18, CELL_HEATER);
    solver.paintCircle(nx * 0.46, ny * 0.76, ny * 0.06, CELL_COOLER);
  } else if (presetId === 'karman-vortex') {
    solver.params.inflowSpeed = 2.45;
    solver.params.viscosity = 0.00045;
    solver.params.vorticityConfinement = 0.36;
    solver.params.buoyancy = 0.0;
    solver.resetFields();

    // Primary bluff cylinder + slightly offset downstream cylinder to trigger immediate vortex street
    solver.paintCircle(nx * 0.24, ny * 0.49, ny * 0.095, CELL_SOLID);
    solver.paintCircle(nx * 0.46, ny * 0.53, ny * 0.055, CELL_HEATER);

    // Small initial transverse perturbation to kick off symmetry breaking immediately
    for (let j = Math.floor(ny * 0.4); j < Math.floor(ny * 0.6); j++) {
      solver.v[solver.vIdx(Math.floor(nx * 0.30), j)] = 0.35;
    }
  }
}

export function applyFEAPreset(topo, presetId) {
  const { nelx, nely } = topo;
  topo.clearBoundaryConditions();

  if (presetId === 'fea-cantilever') {
    topo.params.volfrac = 0.40;
    topo.params.penal = 3.0;
    topo.params.rmin = 1.8;

    // Left wall top & bottom mounting lugs pinned (realistic aerospace bracket)
    const lugH = Math.max(4, Math.floor(nely * 0.22));
    for (let y = 0; y <= lugH; y++) {
      topo.setSupport(0, y, true, true);
    }
    for (let y = nely - lugH; y <= nely; y++) {
      topo.setSupport(0, y, true, true);
    }

    // Central circular keep-out bore hole + solid boss ring around it
    const cx = nelx * 0.42;
    const cy = nely * 0.50;
    const rOuter = nely * 0.22;
    const rInner = nely * 0.14;
    topo.paintPassiveCircle(cx, cy, rOuter, PASSIVE_SOLID);
    topo.paintPassiveCircle(cx, cy, rInner, PASSIVE_VOID);

    // Tip downward load at right center
    const midY = Math.floor(nely * 0.5);
    topo.addLoad(nelx, midY - 1, 0, 0.5);
    topo.addLoad(nelx, midY, 0, 1.0);
    topo.addLoad(nelx, midY + 1, 0, 0.5);
  } else if (presetId === 'fea-mbb-bridge') {
    topo.params.volfrac = 0.44;
    topo.params.penal = 3.0;
    topo.params.rmin = 1.9;

    // Bottom-left pin support & bottom-right roller support (full span arch bridge!)
    topo.setSupport(0, nely, true, true);
    topo.setSupport(1, nely, true, true);
    topo.setSupport(nelx, nely, false, true);
    topo.setSupport(nelx - 1, nely, false, true);

    // Three deck loads along top/bottom span
    topo.addLoad(Math.floor(nelx * 0.25), 0, 0, 0.7);
    topo.addLoad(Math.floor(nelx * 0.50), 0, 0, 1.2);
    topo.addLoad(Math.floor(nelx * 0.75), 0, 0, 0.7);
  } else if (presetId === 'fea-bifurcated') {
    topo.params.volfrac = 0.38;
    topo.params.penal = 3.0;
    topo.params.rmin = 1.75;

    // Left center root clamp
    const y0 = Math.floor(nely * 0.32);
    const y1 = Math.floor(nely * 0.68);
    for (let y = y0; y <= y1; y++) {
      topo.setSupport(0, y, true, true);
    }

    // Two separated tip loads (upper-right & lower-right) + axial tension
    topo.addLoad(nelx, Math.floor(nely * 0.18), 0.25, -0.9);
    topo.addLoad(nelx, Math.floor(nely * 0.82), 0.25, 0.9);
    topo.addLoad(Math.floor(nelx * 0.72), Math.floor(nely * 0.50), 0.4, 0.0);
  }

  topo.resetDensities();
}
