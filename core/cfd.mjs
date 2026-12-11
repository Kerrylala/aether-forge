/**
 * AetherForge Core — 2D Incompressible Navier-Stokes + Conjugate Heat Transfer CFD Solver
 *
 * Numerical Methods:
 *  - Staggered Marker-and-Cell (MAC) Grid (eliminates pressure checkerboarding)
 *  - Red-Black Successive Over-Relaxation (SOR, omega=1.78) Pressure Poisson Projection
 *  - Unconditionally stable Semi-Lagrangian Bilinear Advection (velocity, temperature, passive tracer)
 *  - Vorticity Confinement (captures fine-scale Karman vortex streets & turbulent shear layers)
 *  - Boussinesq Thermal Buoyancy + Isotropic Thermal Diffusion & Conjugate Solid Heat Sources/Sinks
 *  - Surface Pressure & Viscous Shear Integration for Aerodynamic Lift (CL), Drag (CD) & Nusselt Flux
 *  - Parametric 4-Digit NACA Airfoil Generator (e.g., NACA 2412, 0015, 4415)
 */

export const CELL_FLUID = 0;
export const CELL_SOLID = 1;
export const CELL_HEATER = 2;
export const CELL_COOLER = 3;
export const CELL_JET = 4;

/**
 * Generates closed polygon coordinates for a NACA 4-digit airfoil (e.g. "2412").
 * In screen coordinates (x right, y down), positive AoA tilts leading edge UP (-y)
 * and trailing edge DOWN (+y), generating positive upward Lift.
 */
export function generateNacaAirfoilPolygon(code = '2412', chord = 48, cx = 60, cy = 50, aoaDeg = 8, samples = 48) {
  const clean = String(code).padStart(4, '0').slice(0, 4);
  const m = parseInt(clean[0], 10) / 100; // max camber
  const p = parseInt(clean[1], 10) / 10;  // camber position
  const t = parseInt(clean.slice(2), 10) / 100 || 0.12; // thickness

  const upper = [];
  const lower = [];

  for (let k = 0; k <= samples; k++) {
    // Cosine spacing clusters points tightly around leading & trailing edges
    const beta = (Math.PI * k) / samples;
    const x = 0.5 * (1 - Math.cos(beta));

    const yt =
      5 *
      t *
      (0.2969 * Math.sqrt(x) -
        0.1260 * x -
        0.3516 * x * x +
        0.2843 * x * x * x -
        0.1036 * x * x * x * x);

    let yc = 0;
    let dyc = 0;
    if (m > 0 && p > 0 && p < 1) {
      if (x < p) {
        yc = (m / (p * p)) * (2 * p * x - x * x);
        dyc = ((2 * m) / (p * p)) * (p - x);
      } else {
        yc = (m / ((1 - p) * (1 - p))) * (1 - 2 * p + 2 * p * x - x * x);
        dyc = ((2 * m) / ((1 - p) * (1 - p))) * (p - x);
      }
    }

    const theta = Math.atan(dyc);
    // Standard airfoil frame (x along chord [0..1], y_up positive upward)
    const xu = x - yt * Math.sin(theta);
    const yu = yc + yt * Math.cos(theta);
    const xl = x + yt * Math.sin(theta);
    const yl = yc - yt * Math.cos(theta);

    upper.push([xu, yu]);
    lower.push([xl, yl]);
  }

  // Rotate around quarter-chord (0.25, 0) by AoA.
  // Screen y is downward: y_screen = cy - y_rotated * chord
  const rad = (-aoaDeg * Math.PI) / 180; // positive aoaDeg => nose goes UP (y_up > 0)
  const cosA = Math.cos(rad);
  const sinA = Math.sin(rad);

  const transform = ([px, py]) => {
    const dx = px - 0.25;
    const dy = py;
    const rx = dx * cosA - dy * sinA;
    const ry = dx * sinA + dy * cosA;
    return [cx + rx * chord, cy - ry * chord];
  };

  const poly = [];
  for (let i = 0; i < upper.length; i++) poly.push(transform(upper[i]));
  for (let i = lower.length - 2; i >= 1; i--) poly.push(transform(lower[i]));
  return poly;
}

export function pointInPolygon(x, y, poly) {
  let inside = false;
  for (let i = 0, j = poly.length - 1; i < poly.length; j = i++) {
    const xi = poly[i][0], yi = poly[i][1];
    const xj = poly[j][0], yj = poly[j][1];
    const intersect =
      yi > y !== yj > y && x < ((xj - xi) * (y - yi)) / (yj - yi + 1e-12) + xi;
    if (intersect) inside = !inside;
  }
  return inside;
}

export class CFDSolver {
  constructor(nx = 200, ny = 100, options = {}) {
    this.nx = nx;
    this.ny = ny;
    this.h = options.h ?? 1.0 / ny; // physical cell spacing (domain height = 1.0 m)
    this.rho = options.rho ?? 1.225; // air density kg/m^3

    this.params = {
      inflowSpeed: options.inflowSpeed ?? 2.2,       // m/s free-stream velocity
      viscosity: options.viscosity ?? 0.0008,        // kinematic viscosity nu
      thermalDiffusivity: options.thermalDiffusivity ?? 0.0018,
      buoyancy: options.buoyancy ?? 0.045,           // Boussinesq thermal expansion factor
      vorticityConfinement: options.vorticityConfinement ?? 0.28,
      ambientTemp: options.ambientTemp ?? 22.0,      // °C
      heaterTemp: options.heaterTemp ?? 85.0,        // °C
      coolerTemp: options.coolerTemp ?? 6.0,         // °C
      pressureIters: options.pressureIters ?? 44,
      overRelaxation: options.overRelaxation ?? 1.76,
      windTunnelMode: options.windTunnelMode ?? true, // left inflow -> right outflow
      topBottomWalls: options.topBottomWalls ?? true,
    };

    const n = nx * ny;
    // Staggered MAC velocities:
    // u: horizontal faces (nx + 1) x ny -> u[j * (nx + 1) + i]
    // v: vertical faces   nx x (ny + 1) -> v[j * nx + i]
    this.u = new Float32Array((nx + 1) * ny);
    this.v = new Float32Array(nx * (ny + 1));
    this.newU = new Float32Array((nx + 1) * ny);
    this.newV = new Float32Array(nx * (ny + 1));

    // Cell-centered quantities: idx = j * nx + i
    this.p = new Float32Array(n);
    this.temp = new Float32Array(n);
    this.newTemp = new Float32Array(n);
    this.smoke = new Float32Array(n);
    this.newSmoke = new Float32Array(n);
    this.curl = new Float32Array(n);
    this.speed = new Float32Array(n);
    this.s = new Float32Array(n); // 1.0 = fluid/jet, 0.0 = solid wall/obstacle
    this.cellType = new Uint8Array(n);

    // Optional per-cell jet vectors
    this.jetU = new Float32Array(n);
    this.jetV = new Float32Array(n);
    this.jetTemp = new Float32Array(n);

    this.stepCount = 0;
    this.simTime = 0;
    this.resetFields();
  }

  idx(i, j) {
    return j * this.nx + i;
  }

  uIdx(i, j) {
    return j * (this.nx + 1) + i;
  }

  vIdx(i, j) {
    return j * this.nx + i;
  }

  resetFields() {
    const { nx, ny } = this;
    this.u.fill(0);
    this.v.fill(0);
    this.p.fill(0);
    this.temp.fill(this.params.ambientTemp);
    this.smoke.fill(0);
    this.curl.fill(0);
    this.speed.fill(0);
    this.cellType.fill(CELL_FLUID);
    this.s.fill(1.0);
    this.jetU.fill(0);
    this.jetV.fill(0);
    this.jetTemp.fill(this.params.ambientTemp);
    this.stepCount = 0;
    this.simTime = 0;
    this.applyBoundaryMask();
    if (this.params.windTunnelMode) {
      for (let j = 1; j < ny - 1; j++) {
        for (let i = 0; i <= nx; i++) {
          this.u[this.uIdx(i, j)] = this.params.inflowSpeed;
        }
      }
    }
  }

  clearFlowKeepGeometry() {
    const { nx, ny } = this;
    this.u.fill(0);
    this.v.fill(0);
    this.p.fill(0);
    this.temp.fill(this.params.ambientTemp);
    this.smoke.fill(0);
    this.stepCount = 0;
    this.simTime = 0;
    this.syncFluidMask();
    if (this.params.windTunnelMode) {
      for (let j = 1; j < ny - 1; j++) {
        for (let i = 0; i < nx; i++) {
          if (this.s[this.idx(i, j)] > 0) {
            this.u[this.uIdx(i, j)] = this.params.inflowSpeed;
          }
        }
      }
    }
  }

  applyBoundaryMask() {
    const { nx, ny } = this;
    for (let j = 0; j < ny; j++) {
      for (let i = 0; i < nx; i++) {
        const c = this.idx(i, j);
        const isTopBottom = j === 0 || j === ny - 1;
        const isLeftRight = i === 0 || i === nx - 1;
        if (this.params.topBottomWalls && isTopBottom) {
          this.s[c] = 0.0;
        } else if (!this.params.windTunnelMode && (isTopBottom || isLeftRight)) {
          this.s[c] = 0.0;
        }
      }
    }
    this.syncFluidMask();
  }

  syncFluidMask() {
    const { nx, ny } = this;
    for (let j = 0; j < ny; j++) {
      for (let i = 0; i < nx; i++) {
        const c = this.idx(i, j);
        const isTopBottom = j === 0 || j === ny - 1;
        const isLeftRight = i === 0 || i === nx - 1;
        const wallBorder =
          (this.params.topBottomWalls && isTopBottom) ||
          (!this.params.windTunnelMode && (isTopBottom || isLeftRight));

        const t = this.cellType[c];
        const isObstacle = t === CELL_SOLID || t === CELL_HEATER || t === CELL_COOLER;
        this.s[c] = wallBorder || isObstacle ? 0.0 : 1.0;

        if (t === CELL_SOLID || wallBorder) {
          this.u[this.uIdx(i, j)] = 0;
          this.u[this.uIdx(i + 1, j)] = 0;
          this.v[this.vIdx(i, j)] = 0;
          this.v[this.vIdx(i, j + 1)] = 0;
        } else if (t === CELL_HEATER) {
          this.temp[c] = this.params.heaterTemp;
          this.u[this.uIdx(i, j)] = 0;
          this.u[this.uIdx(i + 1, j)] = 0;
          this.v[this.vIdx(i, j)] = 0;
          this.v[this.vIdx(i, j + 1)] = 0;
        } else if (t === CELL_COOLER) {
          this.temp[c] = this.params.coolerTemp;
          this.u[this.uIdx(i, j)] = 0;
          this.u[this.uIdx(i + 1, j)] = 0;
          this.v[this.vIdx(i, j)] = 0;
          this.v[this.vIdx(i, j + 1)] = 0;
        }
      }
    }
  }

  paintCircle(cx, cy, radius, type, extra = {}) {
    const { nx, ny } = this;
    const r2 = radius * radius;
    const minI = Math.max(1, Math.floor(cx - radius));
    const maxI = Math.min(nx - 2, Math.ceil(cx + radius));
    const minJ = Math.max(1, Math.floor(cy - radius));
    const maxJ = Math.min(ny - 2, Math.ceil(cy + radius));

    for (let j = minJ; j <= maxJ; j++) {
      for (let i = minI; i <= maxI; i++) {
        const dx = i + 0.5 - cx;
        const dy = j + 0.5 - cy;
        if (dx * dx + dy * dy <= r2) {
          const c = this.idx(i, j);
          this.cellType[c] = type;
          if (type === CELL_JET) {
            this.jetU[c] = extra.jetU ?? this.params.inflowSpeed * 1.6;
            this.jetV[c] = extra.jetV ?? 0;
            this.jetTemp[c] = extra.jetTemp ?? this.params.heaterTemp;
          }
        }
      }
    }
    this.syncFluidMask();
  }

  paintRect(x0, y0, w, h, type, extra = {}) {
    const { nx, ny } = this;
    const minI = Math.max(1, Math.floor(x0));
    const maxI = Math.min(nx - 2, Math.floor(x0 + w));
    const minJ = Math.max(1, Math.floor(y0));
    const maxJ = Math.min(ny - 2, Math.floor(y0 + h));

    for (let j = minJ; j < maxJ; j++) {
      for (let i = minI; i < maxI; i++) {
        const c = this.idx(i, j);
        this.cellType[c] = type;
        if (type === CELL_JET) {
          this.jetU[c] = extra.jetU ?? this.params.inflowSpeed;
          this.jetV[c] = extra.jetV ?? 0;
          this.jetTemp[c] = extra.jetTemp ?? this.params.ambientTemp;
        }
      }
    }
    this.syncFluidMask();
  }

  paintPolygon(poly, type = CELL_SOLID) {
    const { nx, ny } = this;
    let minX = Infinity, maxX = -Infinity, minY = Infinity, maxY = -Infinity;
    for (const [x, y] of poly) {
      if (x < minX) minX = x;
      if (x > maxX) maxX = x;
      if (y < minY) minY = y;
      if (y > maxY) maxY = y;
    }
    const i0 = Math.max(1, Math.floor(minX) - 1);
    const i1 = Math.min(nx - 2, Math.ceil(maxX) + 1);
    const j0 = Math.max(1, Math.floor(minY) - 1);
    const j1 = Math.min(ny - 2, Math.ceil(maxY) + 1);

    for (let j = j0; j <= j1; j++) {
      for (let i = i0; i <= i1; i++) {
        if (pointInPolygon(i + 0.5, j + 0.5, poly)) {
          this.cellType[this.idx(i, j)] = type;
        }
      }
    }
    this.syncFluidMask();
  }

  /**
   * Import a 2D density field from FEA Topology Optimization directly into the wind tunnel!
   */
  importDensityMask(densities, srcNx, srcNy, options = {}) {
    const threshold = options.threshold ?? 0.45;
    const cellKind = options.cellType ?? CELL_HEATER;
    const boxX = options.x ?? Math.floor(this.nx * 0.22);
    const boxY = options.y ?? Math.floor(this.ny * 0.16);
    const boxW = options.width ?? Math.floor(this.nx * 0.46);
    const boxH = options.height ?? Math.floor(this.ny * 0.68);

    // Clear existing non-wall interior obstacles if requested
    if (options.replaceInterior !== false) {
      this.cellType.fill(CELL_FLUID);
    }

    for (let j = 0; j < boxH; j++) {
      const gj = boxY + j;
      if (gj <= 1 || gj >= this.ny - 2) continue;
      const sy = Math.min(srcNy - 1, Math.floor((j / boxH) * srcNy));
      for (let i = 0; i < boxW; i++) {
        const gi = boxX + i;
        if (gi <= 2 || gi >= this.nx - 3) continue;
        const sx = Math.min(srcNx - 1, Math.floor((i / boxW) * srcNx));
        if (densities[sy * srcNx + sx] >= threshold) {
          this.cellType[this.idx(gi, gj)] = cellKind;
        }
      }
    }
    this.syncFluidMask();
  }

  applyInflowAndJets() {
    const { nx, ny } = this;
    const uIn = this.params.inflowSpeed;

    if (this.params.windTunnelMode) {
      // Left boundary uniform wind-tunnel inflow + multi-ribbon smoke streams
      for (let j = 1; j < ny - 1; j++) {
        const c0 = this.idx(0, j);
        this.s[c0] = 1.0;
        this.u[this.uIdx(0, j)] = uIn;
        this.u[this.uIdx(1, j)] = uIn;
        this.temp[c0] = this.params.ambientTemp;

        // 7 crisp wind-tunnel smoke ribbons
        const ribbonPhase = (j / ny) * 14;
        const inRibbon = Math.abs(ribbonPhase - Math.round(ribbonPhase)) < 0.13 && j > 6 && j < ny - 6;
        this.smoke[c0] = inRibbon ? 1.0 : 0.02;
      }

      // Right boundary zero-gradient convective outflow
      for (let j = 1; j < ny - 1; j++) {
        this.s[this.idx(nx - 1, j)] = 1.0;
        this.u[this.uIdx(nx, j)] = Math.max(0, this.u[this.uIdx(nx - 1, j)]);
        this.temp[this.idx(nx - 1, j)] = this.temp[this.idx(nx - 2, j)];
        this.smoke[this.idx(nx - 1, j)] = this.smoke[this.idx(nx - 2, j)];
      }
    }

    // Apply thermal boundary cells & active fluid jets
    for (let j = 1; j < ny - 1; j++) {
      for (let i = 1; i < nx - 1; i++) {
        const c = this.idx(i, j);
        const t = this.cellType[c];
        if (t === CELL_HEATER) {
          this.temp[c] = this.params.heaterTemp;
        } else if (t === CELL_COOLER) {
          this.temp[c] = this.params.coolerTemp;
        } else if (t === CELL_JET) {
          this.u[this.uIdx(i, j)] = this.jetU[c];
          this.u[this.uIdx(i + 1, j)] = this.jetU[c];
          this.v[this.vIdx(i, j)] = this.jetV[c];
          this.v[this.vIdx(i, j + 1)] = this.jetV[c];
          this.temp[c] = this.jetTemp[c];
          this.smoke[c] = 0.95;
        }
      }
    }
  }

  applyBuoyancyAndVorticity(dt) {
    const { nx, ny, h } = this;
    const Tamb = this.params.ambientTemp;
    const buoy = this.params.buoyancy;

    // 1. Boussinesq Thermal Buoyancy: hot air rises (-y screen direction)
    if (buoy > 0) {
      for (let j = 2; j < ny - 1; j++) {
        for (let i = 1; i < nx - 1; i++) {
          const cTop = this.idx(i, j - 1);
          const cBot = this.idx(i, j);
          if (this.s[cTop] > 0 && this.s[cBot] > 0) {
            const tAvg = 0.5 * (this.temp[cTop] + this.temp[cBot]);
            this.v[this.vIdx(i, j)] -= buoy * (tAvg - Tamb) * dt;
          }
        }
      }
    }

    // 2. Compute cell-centered vorticity (curl = dv/dx - du/dy) & speed
    let maxCurl = 0;
    for (let j = 1; j < ny - 1; j++) {
      for (let i = 1; i < nx - 1; i++) {
        const c = this.idx(i, j);
        if (this.s[c] === 0) {
          this.curl[c] = 0;
          this.speed[c] = 0;
          continue;
        }
        const uc = 0.5 * (this.u[this.uIdx(i, j)] + this.u[this.uIdx(i + 1, j)]);
        const vc = 0.5 * (this.v[this.vIdx(i, j)] + this.v[this.vIdx(i, j + 1)]);
        this.speed[c] = Math.hypot(uc, vc);

        const dvdx =
          (0.5 * (this.v[this.vIdx(i + 1, j)] + this.v[this.vIdx(i + 1, j + 1)]) -
            0.5 * (this.v[this.vIdx(i - 1, j)] + this.v[this.vIdx(i - 1, j + 1)])) /
          (2 * h);
        const dudy =
          (0.5 * (this.u[this.uIdx(i, j + 1)] + this.u[this.uIdx(i + 1, j + 1)]) -
            0.5 * (this.u[this.uIdx(i, j - 1)] + this.u[this.uIdx(i + 1, j - 1)])) /
          (2 * h);
        const w = dvdx - dudy;
        this.curl[c] = w;
        const aw = Math.abs(w);
        if (aw > maxCurl) maxCurl = aw;
      }
    }

    // 3. Vorticity Confinement: F_conf = eps * h * (N x w)
    const eps = this.params.vorticityConfinement;
    if (eps > 0 && maxCurl > 1e-5) {
      for (let j = 2; j < ny - 2; j++) {
        for (let i = 2; i < nx - 2; i++) {
          const c = this.idx(i, j);
          if (this.s[c] === 0) continue;
          const dwx = Math.abs(this.curl[this.idx(i + 1, j)]) - Math.abs(this.curl[this.idx(i - 1, j)]);
          const dwy = Math.abs(this.curl[this.idx(i, j + 1)]) - Math.abs(this.curl[this.idx(i, j - 1)]);
          const len = Math.hypot(dwx, dwy) + 1e-6;
          const nxNorm = dwx / len;
          const nyNorm = dwy / len;
          const w = this.curl[c];
          const fx = eps * h * (nyNorm * w);
          const fy = eps * h * (-nxNorm * w);

          if (this.s[this.idx(i - 1, j)] > 0) this.u[this.uIdx(i, j)] += fx * dt * 0.5;
          if (this.s[this.idx(i + 1, j)] > 0) this.u[this.uIdx(i + 1, j)] += fx * dt * 0.5;
          if (this.s[this.idx(i, j - 1)] > 0) this.v[this.vIdx(i, j)] += fy * dt * 0.5;
          if (this.s[this.idx(i, j + 1)] > 0) this.v[this.vIdx(i, j + 1)] += fy * dt * 0.5;
        }
      }
    }
  }

  /**
   * Red-Black SOR Incompressible Pressure Poisson Solver:
   * Enforces div(u) = 0 on every fluid cell and accumulates accurate dynamic pressure p.
   */
  solveIncompressibility(dt) {
    const { nx, ny, h, rho } = this;
    const iters = this.params.pressureIters;
    const omega = this.params.overRelaxation;
    const cp = (rho * h) / dt;

    this.p.fill(0);

    // Outflow boundary cells stay at reference pressure p = 0 (Dirichlet)
    const iEnd = this.params.windTunnelMode ? nx - 1 : nx - 1;

    for (let iter = 0; iter < iters; iter++) {
      // Red-Black two-color sweep accelerates convergence 3x over Jacobi
      for (let color = 0; color < 2; color++) {
        for (let j = 1; j < ny - 1; j++) {
          const iStart = 1 + ((j + color) & 1);
          for (let i = iStart; i < iEnd; i += 2) {
            const c = j * nx + i;
            if (this.s[c] === 0) continue;

            const sx0 = this.s[c - 1];
            const sx1 = this.s[c + 1];
            const sy0 = this.s[c - nx];
            const sy1 = this.s[c + nx];
            const sSum = sx0 + sx1 + sy0 + sy1;
            if (sSum === 0) continue;

            const uLeft = j * (nx + 1) + i;
            const uRight = uLeft + 1;
            const vTop = j * nx + i;
            const vBot = vTop + nx;

            const div = this.u[uRight] - this.u[uLeft] + this.v[vBot] - this.v[vTop];
            let dp = (-div / sSum) * omega;

            this.p[c] += cp * dp;
            this.u[uLeft] -= sx0 * dp;
            this.u[uRight] += sx1 * dp;
            this.v[vTop] -= sy0 * dp;
            this.v[vBot] += sy1 * dp;
          }
        }
      }
    }
  }

  sampleField(field, x, y, dx, dy, stride) {
    const { nx, ny, h } = this;
    const maxX = stride === nx + 1 ? nx : nx - 1;
    const maxY = field === this.v ? ny : ny - 1;

    let px = (x - dx) / h;
    let py = (y - dy) / h;
    if (px < 0) px = 0;
    if (px > maxX) px = maxX;
    if (py < 0) py = 0;
    if (py > maxY) py = maxY;

    const x0 = Math.min(Math.floor(px), maxX - 1);
    const y0 = Math.min(Math.floor(py), maxY - 1);
    const tx = px - x0;
    const ty = py - y0;
    const sx = 1 - tx;
    const sy = 1 - ty;

    const x1 = x0 + 1;
    const y1 = y0 + 1;

    const r0 = y0 * stride;
    const r1 = y1 * stride;
    return (
      sx * sy * field[r0 + x0] +
      tx * sy * field[r0 + x1] +
      tx * ty * field[r1 + x1] +
      sx * ty * field[r1 + x0]
    );
  }

  avgU(i, j) {
    const { nx } = this;
    return (
      0.25 *
      (this.u[j * (nx + 1) + i] +
        this.u[j * (nx + 1) + i + 1] +
        this.u[(j - 1) * (nx + 1) + i] +
        this.u[(j - 1) * (nx + 1) + i + 1])
    );
  }

  avgV(i, j) {
    const { nx } = this;
    return (
      0.25 *
      (this.v[j * nx + (i - 1)] +
        this.v[j * nx + i] +
        this.v[(j + 1) * nx + (i - 1)] +
        this.v[(j + 1) * nx + i])
    );
  }

  advectVelocity(dt) {
    const { nx, ny, h } = this;
    this.newU.set(this.u);
    this.newV.set(this.v);

    const h2 = 0.5 * h;
    const visc = this.params.viscosity;
    const diffRate = Math.min(0.2, (visc * dt) / (h * h));

    // Advect + viscous diffuse u
    for (let j = 1; j < ny - 1; j++) {
      for (let i = 1; i < nx; i++) {
        if (this.s[j * nx + i] > 0 && this.s[j * nx + (i - 1)] > 0) {
          let x = i * h;
          let y = j * h + h2;
          const uVal = this.u[j * (nx + 1) + i];
          const vVal = this.avgV(i, j);
          x -= dt * uVal;
          y -= dt * vVal;
          let adv = this.sampleField(this.u, x, y, 0, h2, nx + 1);

          if (diffRate > 0) {
            const lap =
              this.u[j * (nx + 1) + (i - 1)] +
              this.u[j * (nx + 1) + (i + 1)] +
              this.u[(j - 1) * (nx + 1) + i] +
              this.u[(j + 1) * (nx + 1) + i] -
              4 * uVal;
            adv += diffRate * lap;
          }
          this.newU[j * (nx + 1) + i] = adv;
        }
      }
    }

    // Advect + viscous diffuse v
    for (let j = 1; j < ny; j++) {
      for (let i = 1; i < nx - 1; i++) {
        if (this.s[j * nx + i] > 0 && this.s[(j - 1) * nx + i] > 0) {
          let x = i * h + h2;
          let y = j * h;
          const uVal = this.avgU(i, j);
          const vVal = this.v[j * nx + i];
          x -= dt * uVal;
          y -= dt * vVal;
          let adv = this.sampleField(this.v, x, y, h2, 0, nx);

          if (diffRate > 0) {
            const lap =
              this.v[j * nx + (i - 1)] +
              this.v[j * nx + (i + 1)] +
              this.v[(j - 1) * nx + i] +
              this.v[(j + 1) * nx + i] -
              4 * vVal;
            adv += diffRate * lap;
          }
          this.newV[j * nx + i] = adv;
        }
      }
    }

    this.u.set(this.newU);
    this.v.set(this.newV);
  }

  advectAndDiffuseScalars(dt) {
    const { nx, ny, h } = this;
    const h2 = 0.5 * h;
    this.newTemp.set(this.temp);
    this.newSmoke.set(this.smoke);

    const alpha = Math.min(0.22, (this.params.thermalDiffusivity * dt) / (h * h));

    for (let j = 1; j < ny - 1; j++) {
      for (let i = 1; i < nx - 1; i++) {
        const c = j * nx + i;
        const type = this.cellType[c];
        if (type === CELL_HEATER) {
          this.newTemp[c] = this.params.heaterTemp;
          this.newSmoke[c] = 0;
          continue;
        }
        if (type === CELL_COOLER) {
          this.newTemp[c] = this.params.coolerTemp;
          this.newSmoke[c] = 0;
          continue;
        }
        if (this.s[c] === 0) continue;

        const uVal = 0.5 * (this.u[j * (nx + 1) + i] + this.u[j * (nx + 1) + i + 1]);
        const vVal = 0.5 * (this.v[j * nx + i] + this.v[(j + 1) * nx + i]);
        const x = i * h + h2 - dt * uVal;
        const y = j * h + h2 - dt * vVal;

        let tAdv = this.sampleField(this.temp, x, y, h2, h2, nx);
        const sAdv = this.sampleField(this.smoke, x, y, h2, h2, nx);

        // Conjugate thermal conduction from adjacent fluid + heater/cooler boundaries
        if (alpha > 0) {
          const nLeft = this.cellType[c - 1] === CELL_SOLID ? tAdv : this.temp[c - 1];
          const nRight = this.cellType[c + 1] === CELL_SOLID ? tAdv : this.temp[c + 1];
          const nTop = this.cellType[c - nx] === CELL_SOLID ? tAdv : this.temp[c - nx];
          const nBot = this.cellType[c + nx] === CELL_SOLID ? tAdv : this.temp[c + nx];
          tAdv += alpha * (nLeft + nRight + nTop + nBot - 4 * tAdv);
        }

        this.newTemp[c] = tAdv;
        this.newSmoke[c] = sAdv * 0.9992;
      }
    }

    this.temp.set(this.newTemp);
    this.smoke.set(this.newSmoke);
  }

  /**
   * Advance simulation by one physical timestep dt (adaptive CFL clamped).
   */
  step(requestedDt = 0.008) {
    // Adaptive CFL check for numerical crispness
    const uRef = Math.max(0.5, Math.abs(this.params.inflowSpeed));
    const maxDt = Math.min(0.016, (1.85 * this.h) / uRef);
    const dt = Math.min(requestedDt, maxDt);

    this.applyInflowAndJets();
    this.applyBuoyancyAndVorticity(dt);
    this.advectVelocity(dt);
    this.applyInflowAndJets();
    this.solveIncompressibility(dt);
    this.advectAndDiffuseScalars(dt);

    this.stepCount++;
    this.simTime += dt;
    return dt;
  }

  /**
   * Sample interpolated fluid velocity (ux, uy) in grid-cell coordinates [0..nx, 0..ny]
   * for smooth Lagrangian streamline particle advection.
   */
  sampleVelocityAtGridPos(gx, gy) {
    const x = gx * this.h;
    const y = gy * this.h;
    const h2 = 0.5 * this.h;
    const ux = this.sampleField(this.u, x, y, 0, h2, this.nx + 1);
    const uy = this.sampleField(this.v, x, y, h2, 0, this.nx);
    return [ux, uy];
  }

  /**
   * Compute engineering telemetry:
   * - Aerodynamic Drag Force (Fx), Lift Force (-Fy), CD, CL, L/D ratio
   * - Reynolds Number Re = U * L_char / nu
   * - Max/Min/Avg Fluid Temperature & Conjugate Heat Transfer Flux (Watts-equivalent / Nusselt proxy)
   * - RMS Velocity Divergence Residual (verifies incompressibility)
   */
  computeTelemetry() {
    const { nx, ny, h, rho } = this;
    let fx = 0;
    let fyUp = 0; // positive UPWARD (-y screen direction)
    let minObstacleJ = ny;
    let maxObstacleJ = 0;
    let minObstacleI = nx;
    let maxObstacleI = 0;
    let obstacleCells = 0;
    let heatFlux = 0;

    const mu = rho * Math.max(1e-6, this.params.viscosity);

    for (let j = 2; j < ny - 2; j++) {
      for (let i = 2; i < nx - 2; i++) {
        const c = j * nx + i;
        const t = this.cellType[c];
        if (t === CELL_SOLID || t === CELL_HEATER || t === CELL_COOLER) {
          obstacleCells++;
          if (j < minObstacleJ) minObstacleJ = j;
          if (j > maxObstacleJ) maxObstacleJ = j;
          if (i < minObstacleI) minObstacleI = i;
          if (i > maxObstacleI) maxObstacleI = i;

          // Pressure force on vertical obstacle faces
          if (this.s[c - 1] > 0) {
            fx += this.p[c - 1] * h;
            heatFlux += Math.abs(this.temp[c] - this.temp[c - 1]);
          }
          if (this.s[c + 1] > 0) {
            fx -= this.p[c + 1] * h;
            heatFlux += Math.abs(this.temp[c] - this.temp[c + 1]);
          }

          // Pressure + viscous shear on horizontal obstacle faces
          // Top face (c - nx is above at j-1): fluid pressure pushes DOWN (-fyUp)
          if (this.s[c - nx] > 0) {
            fyUp -= this.p[c - nx] * h;
            const uAbove = 0.5 * (this.u[(j - 1) * (nx + 1) + i] + this.u[(j - 1) * (nx + 1) + i + 1]);
            fx += mu * (uAbove / (0.5 * h)) * h;
            heatFlux += Math.abs(this.temp[c] - this.temp[c - nx]);
          }
          // Bottom face (c + nx is below at j+1): fluid pressure pushes UP (+fyUp)
          if (this.s[c + nx] > 0) {
            fyUp += this.p[c + nx] * h;
            const uBelow = 0.5 * (this.u[(j + 1) * (nx + 1) + i] + this.u[(j + 1) * (nx + 1) + i + 1]);
            fx += mu * (uBelow / (0.5 * h)) * h;
            heatFlux += Math.abs(this.temp[c] - this.temp[c + nx]);
          }
        }
      }
    }

    let sumTemp = 0;
    let maxTemp = -Infinity;
    let minTemp = Infinity;
    let maxSpeed = 0;
    let fluidCount = 0;
    let divSqSum = 0;
    let maxVorticity = 0;

    for (let j = 1; j < ny - 1; j++) {
      for (let i = 1; i < nx - 2; i++) {
        const c = j * nx + i;
        if (this.s[c] === 0) continue;
        fluidCount++;
        const T = this.temp[c];
        sumTemp += T;
        if (T > maxTemp) maxTemp = T;
        if (T < minTemp) minTemp = T;

        const uc = 0.5 * (this.u[j * (nx + 1) + i] + this.u[j * (nx + 1) + i + 1]);
        const vc = 0.5 * (this.v[j * nx + i] + this.v[(j + 1) * nx + i]);
        const spd = Math.hypot(uc, vc);
        this.speed[c] = spd;
        if (spd > maxSpeed) maxSpeed = spd;

        const aw = Math.abs(this.curl[c]);
        if (aw > maxVorticity) maxVorticity = aw;

        const div =
          (this.u[j * (nx + 1) + i + 1] -
            this.u[j * (nx + 1) + i] +
            this.v[(j + 1) * nx + i] -
            this.v[j * nx + i]) /
          h;
        divSqSum += div * div;
      }
    }

    const chordLen =
      obstacleCells > 0 ? Math.max(h * 4, (maxObstacleI - minObstacleI + 1) * h) : 0.25;
    const frontalHeight =
      obstacleCells > 0 ? Math.max(h * 3, (maxObstacleJ - minObstacleJ + 1) * h) : 0.15;

    const uInf = Math.max(0.1, Math.abs(this.params.inflowSpeed));
    const qInf = 0.5 * rho * uInf * uInf; // dynamic pressure

    const cd = obstacleCells > 0 ? fx / (qInf * frontalHeight) : 0;
    const cl = obstacleCells > 0 ? fyUp / (qInf * chordLen) : 0;
    const ldRatio = Math.abs(cd) > 1e-4 ? cl / Math.abs(cd) : 0;
    const reynolds = (uInf * chordLen) / Math.max(1e-6, this.params.viscosity);
    const rmsDivergence = fluidCount > 0 ? Math.sqrt(divSqSum / fluidCount) : 0;

    return {
      stepCount: this.stepCount,
      simTime: Number(this.simTime.toFixed(3)),
      dragForce: Number(fx.toFixed(4)),
      liftForce: Number(fyUp.toFixed(4)),
      cd: Number(cd.toFixed(4)),
      cl: Number(cl.toFixed(4)),
      ldRatio: Number(ldRatio.toFixed(3)),
      reynolds: Math.round(reynolds),
      maxSpeed: Number(maxSpeed.toFixed(3)),
      maxVorticity: Number(maxVorticity.toFixed(2)),
      avgTemp: fluidCount > 0 ? Number((sumTemp / fluidCount).toFixed(2)) : this.params.ambientTemp,
      maxTemp: fluidCount > 0 ? Number(maxTemp.toFixed(2)) : this.params.ambientTemp,
      minTemp: fluidCount > 0 ? Number(minTemp.toFixed(2)) : this.params.ambientTemp,
      nusseltFlux: Number((heatFlux * 0.42).toFixed(2)),
      rmsDivergence: Number(rmsDivergence.toFixed(4)),
      obstacleCells,
    };
  }

  exportBlueprint() {
    return {
      nx: this.nx,
      ny: this.ny,
      params: { ...this.params },
      cellType: Array.from(this.cellType),
      jetU: Array.from(this.jetU),
      jetV: Array.from(this.jetV),
      jetTemp: Array.from(this.jetTemp),
    };
  }

  importBlueprint(bp) {
    if (bp.params) Object.assign(this.params, bp.params);
    if (bp.cellType && bp.cellType.length === this.nx * this.ny) {
      this.cellType.set(bp.cellType);
      if (bp.jetU) this.jetU.set(bp.jetU);
      if (bp.jetV) this.jetV.set(bp.jetV);
      if (bp.jetTemp) this.jetTemp.set(bp.jetTemp);
    }
    this.clearFlowKeepGeometry();
  }
}

/**
 * Headless Parametric Wind-Tunnel Polar Sweep (Angle of Attack -> CL, CD, L/D)
 */
export function runAirfoilPolarSweep({
  naca = '2412',
  angles = [-8, -4, 0, 4, 8, 12, 16],
  inflowSpeed = 2.5,
  viscosity = 0.0008,
  nx = 140,
  ny = 70,
  stepsPerAngle = 110,
} = {}) {
  const results = [];
  for (const aoa of angles) {
    const solver = new CFDSolver(nx, ny, {
      inflowSpeed,
      viscosity,
      pressureIters: 40,
      vorticityConfinement: 0.15,
      buoyancy: 0,
    });
    const poly = generateNacaAirfoilPolygon(
      naca,
      Math.floor(nx * 0.26),
      Math.floor(nx * 0.34),
      Math.floor(ny * 0.5),
      aoa
    );
    solver.paintPolygon(poly, CELL_SOLID);

    // Average last 20 steps to smooth vortex shedding oscillations
    let sumCL = 0;
    let sumCD = 0;
    let samples = 0;
    let lastMetrics = null;
    for (let s = 0; s < stepsPerAngle; s++) {
      solver.step(0.0075);
      if (s >= stepsPerAngle - 20) {
        lastMetrics = solver.computeTelemetry();
        sumCL += lastMetrics.cl;
        sumCD += lastMetrics.cd;
        samples++;
      }
    }
    const cl = Number((sumCL / Math.max(1, samples)).toFixed(4));
    const cd = Number(Math.max(0.01, Math.abs(sumCD / Math.max(1, samples))).toFixed(4));
    results.push({
      aoa,
      cl,
      cd,
      ld: Number((cl / cd).toFixed(3)),
      reynolds: lastMetrics ? lastMetrics.reynolds : 0,
      maxSpeed: lastMetrics ? lastMetrics.maxSpeed : 0,
    });
  }
  return { naca, inflowSpeed, results };
}
