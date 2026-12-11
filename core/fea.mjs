/**
 * AetherForge Core — 2D Q4 Finite Element Elasticity (Matrix-Free PCG)
 *                    + SIMP Structural Topology Optimization
 *                    + Marching-Squares Iso-Contour CAD (DXF & SVG) Exporter
 */

/**
 * Compute exact 8x8 Q4 bilinear plane-stress element stiffness matrix KE
 * and center strain-stress matrix DB0 via 2x2 Gauss-Legendre quadrature.
 *
 * Node ordering per element (i, j):
 *   n0: (i,   j)   top-left
 *   n1: (i+1, j)   top-right
 *   n2: (i+1, j+1) bottom-right
 *   n3: (i,   j+1) bottom-left
 */
export function buildQ4ElementMatrices(E0 = 1.0, nu = 0.3) {
  const c = E0 / (1 - nu * nu);
  const D = [
    [c, c * nu, 0],
    [c * nu, c, 0],
    [0, 0, c * ((1 - nu) / 2)],
  ];

  const KE = new Float64Array(64);
  const gp = 1 / Math.sqrt(3);
  const gaussPoints = [
    [-gp, -gp],
    [gp, -gp],
    [gp, gp],
    [-gp, gp],
  ];

  const computeB = (xi, eta) => {
    // dN/dxi and dN/deta multiplied by 2 (since dx/dxi = 0.5 for unit element)
    const dNdx = [
      -0.5 * (1 - eta),
      0.5 * (1 - eta),
      0.5 * (1 + eta),
      -0.5 * (1 + eta),
    ];
    const dNdy = [
      -0.5 * (1 - xi),
      -0.5 * (1 + xi),
      0.5 * (1 + xi),
      0.5 * (1 - xi),
    ];

    // B is 3 x 8
    const B = [new Float64Array(8), new Float64Array(8), new Float64Array(8)];
    for (let n = 0; n < 4; n++) {
      B[0][2 * n] = dNdx[n];
      B[1][2 * n + 1] = dNdy[n];
      B[2][2 * n] = dNdy[n];
      B[2][2 * n + 1] = dNdx[n];
    }
    return B;
  };

  const detJ = 0.25; // unit square element [0,1]x[0,1] mapped from [-1,1]x[-1,1]

  for (const [xi, eta] of gaussPoints) {
    const B = computeB(xi, eta);
    // DB = D * B (3 x 8)
    const DB = [new Float64Array(8), new Float64Array(8), new Float64Array(8)];
    for (let r = 0; r < 3; r++) {
      for (let col = 0; col < 8; col++) {
        DB[r][col] = D[r][0] * B[0][col] + D[r][1] * B[1][col] + D[r][2] * B[2][col];
      }
    }
    // KE += B^T * DB * detJ
    for (let r = 0; r < 8; r++) {
      for (let col = 0; col < 8; col++) {
        KE[r * 8 + col] +=
          (B[0][r] * DB[0][col] + B[1][r] * DB[1][col] + B[2][r] * DB[2][col]) * detJ;
      }
    }
  }

  // Center point (xi=0, eta=0) DB matrix for Von Mises stress evaluation
  const B0 = computeB(0, 0);
  const DB0 = [new Float64Array(8), new Float64Array(8), new Float64Array(8)];
  for (let r = 0; r < 3; r++) {
    for (let col = 0; col < 8; col++) {
      DB0[r][col] = D[r][0] * B0[0][col] + D[r][1] * B0[1][col] + D[r][2] * B0[2][col];
    }
  }

  return { KE, DB0 };
}

export const PASSIVE_FREE = 0;
export const PASSIVE_SOLID = 1;
export const PASSIVE_VOID = 2;

export class TopologyOptimizer {
  constructor(nelx = 72, nely = 36, options = {}) {
    this.nelx = nelx;
    this.nely = nely;
    this.nnx = nelx + 1;
    this.nny = nely + 1;
    this.ndof = 2 * this.nnx * this.nny;

    this.params = {
      volfrac: options.volfrac ?? 0.42,
      penal: options.penal ?? 3.0,
      rmin: options.rmin ?? 1.8,
      E0: options.E0 ?? 1.0,
      Emin: options.Emin ?? 1e-6,
      nu: options.nu ?? 0.3,
      cgMaxIters: options.cgMaxIters ?? 220,
      cgTol: options.cgTol ?? 1e-5,
      moveLimit: options.moveLimit ?? 0.2,
    };

    const { KE, DB0 } = buildQ4ElementMatrices(this.params.E0, this.params.nu);
    this.KE = KE;
    this.DB0 = DB0;

    const nElem = nelx * nely;
    this.rho = new Float64Array(nElem);
    this.newRho = new Float64Array(nElem);
    this.dc = new Float64Array(nElem);
    this.dcFiltered = new Float64Array(nElem);
    this.strainEnergy = new Float32Array(nElem);
    this.vonMises = new Float32Array(nElem);
    this.passive = new Uint8Array(nElem); // 0=free, 1=solid, 2=void

    // Boundary conditions & external nodal forces
    this.fixedDof = new Uint8Array(this.ndof); // 1 = Dirichlet u_d = 0
    this.forces = new Float64Array(this.ndof);
    this.u = new Float64Array(this.ndof);

    // Preallocated PCG scratch buffers (zero GC pressure!)
    this._r = new Float64Array(this.ndof);
    this._z = new Float64Array(this.ndof);
    this._p = new Float64Array(this.ndof);
    this._Ap = new Float64Array(this.ndof);
    this._invDiag = new Float64Array(this.ndof);

    // Precompute element DOF lookup table (nElem * 8)
    this.edof = new Int32Array(nElem * 8);
    for (let ey = 0; ey < nely; ey++) {
      for (let ex = 0; ex < nelx; ex++) {
        const e = ey * nelx + ex;
        const n0 = ey * this.nnx + ex;
        const n1 = n0 + 1;
        const n2 = n0 + this.nnx + 1;
        const n3 = n0 + this.nnx;
        const base = e * 8;
        this.edof[base] = 2 * n0;
        this.edof[base + 1] = 2 * n0 + 1;
        this.edof[base + 2] = 2 * n1;
        this.edof[base + 3] = 2 * n1 + 1;
        this.edof[base + 4] = 2 * n2;
        this.edof[base + 5] = 2 * n2 + 1;
        this.edof[base + 6] = 2 * n3;
        this.edof[base + 7] = 2 * n3 + 1;
      }
    }

    this.precomputeFilter();
    this.iteration = 0;
    this.compliance = 0;
    this.maxChange = 1.0;
    this.lastCgIters = 0;
    this.history = [];
    this.resetDensities();
  }

  nodeIndex(nx, ny) {
    const cx = Math.max(0, Math.min(this.nnx - 1, Math.round(nx)));
    const cy = Math.max(0, Math.min(this.nny - 1, Math.round(ny)));
    return cy * this.nnx + cx;
  }

  precomputeFilter() {
    const { nelx, nely } = this;
    const rmin = this.params.rmin;
    const rad = Math.ceil(rmin);
    this._filterOffsets = [];
    for (let dy = -rad; dy <= rad; dy++) {
      for (let dx = -rad; dx <= rad; dx++) {
        const dist = Math.hypot(dx, dy);
        if (dist < rmin) {
          this._filterOffsets.push([dx, dy, rmin - dist]);
        }
      }
    }
    this._cachedRmin = rmin;
  }

  resetDensities() {
    const vf = this.params.volfrac;
    for (let e = 0; e < this.rho.length; e++) {
      if (this.passive[e] === PASSIVE_SOLID) this.rho[e] = 1.0;
      else if (this.passive[e] === PASSIVE_VOID) this.rho[e] = 0.001;
      else this.rho[e] = vf;
    }
    this.u.fill(0);
    this.strainEnergy.fill(0);
    this.vonMises.fill(0);
    this.iteration = 0;
    this.compliance = 0;
    this.maxChange = 1.0;
    this.history = [];
  }

  clearBoundaryConditions() {
    this.fixedDof.fill(0);
    this.forces.fill(0);
    this.passive.fill(PASSIVE_FREE);
  }

  setSupport(nx, ny, fixX = true, fixY = true) {
    const n = this.nodeIndex(nx, ny);
    if (fixX) this.fixedDof[2 * n] = 1;
    if (fixY) this.fixedDof[2 * n + 1] = 1;
  }

  addLoad(nx, ny, fx = 0, fy = 1.0) {
    const n = this.nodeIndex(nx, ny);
    this.forces[2 * n] += fx;
    this.forces[2 * n + 1] += fy;
  }

  paintPassiveCircle(cx, cy, radius, mode = PASSIVE_VOID) {
    const { nelx, nely } = this;
    const r2 = radius * radius;
    for (let ey = 0; ey < nely; ey++) {
      for (let ex = 0; ex < nelx; ex++) {
        const dx = ex + 0.5 - cx;
        const dy = ey + 0.5 - cy;
        if (dx * dx + dy * dy <= r2) {
          const e = ey * nelx + ex;
          this.passive[e] = mode;
          if (mode === PASSIVE_SOLID) this.rho[e] = 1.0;
          else if (mode === PASSIVE_VOID) this.rho[e] = 0.001;
        }
      }
    }
  }

  /**
   * Matrix-Free multiplication: out = K(rho) * vec (respecting Dirichlet fixedDof)
   */
  multiplyK(vec, out) {
    out.fill(0);
    const { KE, edof, rho, ndof, fixedDof } = this;
    const nElem = rho.length;
    const { Emin, E0, penal } = this.params;
    const dE = E0 - Emin;

    for (let e = 0; e < nElem; e++) {
      const Ee = Emin + Math.pow(rho[e], penal) * dE;
      const base = e * 8;

      const d0 = edof[base];
      const d1 = edof[base + 1];
      const d2 = edof[base + 2];
      const d3 = edof[base + 3];
      const d4 = edof[base + 4];
      const d5 = edof[base + 5];
      const d6 = edof[base + 6];
      const d7 = edof[base + 7];

      const v0 = fixedDof[d0] ? 0 : vec[d0];
      const v1 = fixedDof[d1] ? 0 : vec[d1];
      const v2 = fixedDof[d2] ? 0 : vec[d2];
      const v3 = fixedDof[d3] ? 0 : vec[d3];
      const v4 = fixedDof[d4] ? 0 : vec[d4];
      const v5 = fixedDof[d5] ? 0 : vec[d5];
      const v6 = fixedDof[d6] ? 0 : vec[d6];
      const v7 = fixedDof[d7] ? 0 : vec[d7];

      if (
        v0 === 0 && v1 === 0 && v2 === 0 && v3 === 0 &&
        v4 === 0 && v5 === 0 && v6 === 0 && v7 === 0
      ) {
        continue;
      }

      for (let r = 0; r < 8; r++) {
        const dr = edof[base + r];
        if (fixedDof[dr]) continue;
        const kr = r * 8;
        out[dr] +=
          Ee *
          (KE[kr] * v0 +
            KE[kr + 1] * v1 +
            KE[kr + 2] * v2 +
            KE[kr + 3] * v3 +
            KE[kr + 4] * v4 +
            KE[kr + 5] * v5 +
            KE[kr + 6] * v6 +
            KE[kr + 7] * v7);
      }
    }

    for (let d = 0; d < ndof; d++) {
      if (fixedDof[d]) out[d] = 0;
    }
  }

  /**
   * Solve K(rho) * u = F via Jacobi-Preconditioned Conjugate Gradient
   */
  solveFEA() {
    const { ndof, u, forces, fixedDof, edof, rho, KE } = this;
    const { Emin, E0, penal, cgMaxIters, cgTol } = this.params;
    const dE = E0 - Emin;

    // 1. Assemble diagonal Jacobi preconditioner
    const invDiag = this._invDiag;
    invDiag.fill(0);
    for (let e = 0; e < rho.length; e++) {
      const Ee = Emin + Math.pow(rho[e], penal) * dE;
      const base = e * 8;
      for (let r = 0; r < 8; r++) {
        const dr = edof[base + r];
        invDiag[dr] += Ee * KE[r * 8 + r];
      }
    }
    for (let d = 0; d < ndof; d++) {
      if (fixedDof[d]) {
        u[d] = 0;
        invDiag[d] = 0;
      } else {
        invDiag[d] = invDiag[d] > 1e-12 ? 1.0 / invDiag[d] : 1.0;
      }
    }

    // Check force norm
    let fNormSq = 0;
    for (let d = 0; d < ndof; d++) {
      if (!fixedDof[d]) fNormSq += forces[d] * forces[d];
    }
    if (fNormSq < 1e-20) {
      u.fill(0);
      this.lastCgIters = 0;
      return 0;
    }

    const r = this._r;
    const z = this._z;
    const p = this._p;
    const Ap = this._Ap;

    // r = F - K * u (warm start from previous u!)
    this.multiplyK(u, Ap);
    let rz = 0;
    let rNormSq = 0;
    for (let d = 0; d < ndof; d++) {
      if (fixedDof[d]) {
        r[d] = 0;
        z[d] = 0;
        p[d] = 0;
      } else {
        const rd = forces[d] - Ap[d];
        r[d] = rd;
        const zd = invDiag[d] * rd;
        z[d] = zd;
        p[d] = zd;
        rz += rd * zd;
        rNormSq += rd * rd;
      }
    }

    const tolSq = cgTol * cgTol * fNormSq;
    let iter = 0;
    while (iter < cgMaxIters && rNormSq > tolSq) {
      this.multiplyK(p, Ap);
      let pAp = 0;
      for (let d = 0; d < ndof; d++) {
        pAp += p[d] * Ap[d];
      }
      if (Math.abs(pAp) < 1e-24) break;
      const alpha = rz / pAp;

      let nextRz = 0;
      rNormSq = 0;
      for (let d = 0; d < ndof; d++) {
        if (fixedDof[d]) continue;
        u[d] += alpha * p[d];
        const rd = r[d] - alpha * Ap[d];
        r[d] = rd;
        rNormSq += rd * rd;
        const zd = invDiag[d] * rd;
        z[d] = zd;
        nextRz += rd * zd;
      }

      if (rNormSq <= tolSq) {
        iter++;
        break;
      }
      const beta = nextRz / (rz + 1e-30);
      for (let d = 0; d < ndof; d++) {
        if (!fixedDof[d]) p[d] = z[d] + beta * p[d];
      }
      rz = nextRz;
      iter++;
    }

    this.lastCgIters = iter;
    return iter;
  }

  /**
   * Perform one SIMP Topology Optimization iteration:
   *  1. FEA Displacement Solve (K(rho) u = F)
   *  2. Element Strain Energy, Compliance, Sensitivities dc/drho & Von Mises Stress
   *  3. Mesh-Independency Sensitivity Filter
   *  4. Optimality Criteria (OC) Bisection Volume Constraint Update
   */
  step() {
    if (this._cachedRmin !== this.params.rmin) {
      this.precomputeFilter();
    }

    this.solveFEA();

    const { nelx, nely, rho, edof, u, KE, DB0 } = this;
    const { Emin, E0, penal, volfrac, moveLimit } = this.params;
    const dE = E0 - Emin;

    let totalCompliance = 0;
    let maxVM = 0;
    const ue = new Float64Array(8);

    for (let e = 0; e < rho.length; e++) {
      const base = e * 8;
      for (let k = 0; k < 8; k++) ue[k] = u[edof[base + k]];

      // ce = ue^T * KE * ue
      let ce = 0;
      for (let r = 0; r < 8; r++) {
        const kr = r * 8;
        let rowSum = 0;
        for (let col = 0; col < 8; col++) {
          rowSum += KE[kr + col] * ue[col];
        }
        ce += ue[r] * rowSum;
      }

      const re = rho[e];
      const Ee = Emin + Math.pow(re, penal) * dE;
      totalCompliance += Ee * ce;
      this.strainEnergy[e] = Ee * ce;
      this.dc[e] = -penal * Math.pow(re, penal - 1) * dE * ce;

      // Von Mises plane-stress at element centroid
      let sx = 0, sy = 0, txy = 0;
      for (let k = 0; k < 8; k++) {
        sx += DB0[0][k] * ue[k];
        sy += DB0[1][k] * ue[k];
        txy += DB0[2][k] * ue[k];
      }
      const scale = Math.pow(re, 0.5 * penal);
      sx *= scale;
      sy *= scale;
      txy *= scale;
      const vm = Math.sqrt(Math.max(0, sx * sx - sx * sy + sy * sy + 3 * txy * txy));
      this.vonMises[e] = vm;
      if (vm > maxVM) maxVM = vm;
    }

    // Mesh-independency sensitivity filter (Sigmund)
    for (let ey = 0; ey < nely; ey++) {
      for (let ex = 0; ex < nelx; ex++) {
        const e = ey * nelx + ex;
        let sumW = 0;
        let sumVal = 0;
        for (const [dx, dy, w] of this._filterOffsets) {
          const nx = ex + dx;
          const ny = ey + dy;
          if (nx >= 0 && nx < nelx && ny >= 0 && ny < nely) {
            const ne = ny * nelx + nx;
            sumW += w;
            sumVal += w * rho[ne] * this.dc[ne];
          }
        }
        this.dcFiltered[e] = sumVal / Math.max(1e-3, rho[e] * sumW);
      }
    }

    // Optimality Criteria (OC) Lagrangian multiplier bisection
    let l1 = 0.0;
    let l2 = 1e9;
    const targetSum = volfrac * rho.length;

    while ((l2 - l1) / (l1 + l2 + 1e-15) > 1e-4) {
      const lmid = 0.5 * (l2 + l1);
      let volSum = 0;
      for (let e = 0; e < rho.length; e++) {
        if (this.passive[e] === PASSIVE_SOLID) {
          this.newRho[e] = 1.0;
        } else if (this.passive[e] === PASSIVE_VOID) {
          this.newRho[e] = 0.001;
        } else {
          const re = rho[e];
          const Be = Math.max(0, -this.dcFiltered[e] / Math.max(1e-30, lmid));
          const candidate = re * Math.sqrt(Be);
          const lower = Math.max(0.001, re - moveLimit);
          const upper = Math.min(1.0, re + moveLimit);
          this.newRho[e] = candidate < lower ? lower : candidate > upper ? upper : candidate;
        }
        volSum += this.newRho[e];
      }
      if (volSum > targetSum) l1 = lmid;
      else l2 = lmid;
    }

    let maxDiff = 0;
    let actualVol = 0;
    for (let e = 0; e < rho.length; e++) {
      const diff = Math.abs(this.newRho[e] - rho[e]);
      if (diff > maxDiff) maxDiff = diff;
      rho[e] = this.newRho[e];
      actualVol += rho[e];
    }

    this.iteration++;
    this.compliance = totalCompliance;
    this.maxChange = maxDiff;
    const actualVolFrac = actualVol / rho.length;

    const metrics = {
      iteration: this.iteration,
      compliance: Number(totalCompliance.toFixed(4)),
      volfrac: Number(actualVolFrac.toFixed(4)),
      maxChange: Number(maxDiff.toFixed(4)),
      maxVonMises: Number(maxVM.toFixed(4)),
      cgIters: this.lastCgIters,
    };
    this.history.push(metrics);
    if (this.history.length > 240) this.history.shift();
    return metrics;
  }

  /**
   * Marching Squares Iso-Contour Extraction at threshold (default 0.48)
   * Returns array of [x1, y1, x2, y2] line segments in CAD coordinates (mm, Y-up for DXF!).
   */
  extractIsoContourSegments(threshold = 0.48, scaleMm = 10.0) {
    const { nelx, nely, rho } = this;
    // Build padded nodal scalar field (nelx + 2) x (nely + 2) so outer boundaries close cleanly
    const gw = nelx + 2;
    const gh = nely + 2;
    const grid = new Float32Array(gw * gh);
    for (let ey = 0; ey < nely; ey++) {
      for (let ex = 0; ex < nelx; ex++) {
        grid[(ey + 1) * gw + (ex + 1)] = rho[ey * nelx + ex];
      }
    }

    const interp = (v1, v2) => {
      const denom = v2 - v1;
      if (Math.abs(denom) < 1e-6) return 0.5;
      return Math.max(0, Math.min(1, (threshold - v1) / denom));
    };

    const segments = [];

    for (let j = 0; j < gh - 1; j++) {
      for (let i = 0; i < gw - 1; i++) {
        const v0 = grid[j * gw + i];             // top-left
        const v1 = grid[j * gw + (i + 1)];       // top-right
        const v2 = grid[(j + 1) * gw + (i + 1)]; // bottom-right
        const v3 = grid[(j + 1) * gw + i];       // bottom-left

        let mask = 0;
        if (v0 >= threshold) mask |= 1;
        if (v1 >= threshold) mask |= 2;
        if (v2 >= threshold) mask |= 4;
        if (v3 >= threshold) mask |= 8;
        if (mask === 0 || mask === 15) continue;

        // Edge mid/interpolated points in element space [0..nelx, 0..nely]
        const xBase = i - 0.5;
        const yBase = j - 0.5;

        const top = [xBase + interp(v0, v1), yBase];
        const right = [xBase + 1, yBase + interp(v1, v2)];
        const bottom = [xBase + interp(v3, v2), yBase + 1];
        const left = [xBase, yBase + interp(v0, v3)];

        const addSeg = (pA, pB) => {
          segments.push([
            pA[0] * scaleMm,
            pA[1] * scaleMm,
            pB[0] * scaleMm,
            pB[1] * scaleMm,
          ]);
        };

        switch (mask) {
          case 1:
          case 14:
            addSeg(left, top);
            break;
          case 2:
          case 13:
            addSeg(top, right);
            break;
          case 3:
          case 12:
            addSeg(left, right);
            break;
          case 4:
          case 11:
            addSeg(right, bottom);
            break;
          case 5:
            addSeg(left, bottom);
            addSeg(top, right);
            break;
          case 6:
          case 9:
            addSeg(top, bottom);
            break;
          case 7:
          case 8:
            addSeg(left, bottom);
            break;
          case 10:
            addSeg(left, top);
            addSeg(bottom, right);
            break;
        }
      }
    }

    return segments;
  }

  /**
   * Export standard AutoCAD DXF (AC1009 / R12 universal format, opens in AutoCAD, Rhino, SolidWorks, FreeCAD)
   */
  exportDXF(threshold = 0.48, scaleMm = 10.0) {
    const segments = this.extractIsoContourSegments(threshold, scaleMm);
    const totalH = this.nely * scaleMm;
    const totalW = this.nelx * scaleMm;

    const lines = [
      '0', 'SECTION',
      '2', 'HEADER',
      '9', '$ACADVER',
      '1', 'AC1009',
      '9', '$INSUNITS',
      '70', '4', // millimeters
      '0', 'ENDSEC',
      '0', 'SECTION',
      '2', 'ENTITIES',
    ];

    // Bounding envelope reference layer (BOUNDARY_REF)
    const box = [
      [0, 0, totalW, 0],
      [totalW, 0, totalW, totalH],
      [totalW, totalH, 0, totalH],
      [0, totalH, 0, 0],
    ];
    for (const [x1, y1, x2, y2] of box) {
      lines.push(
        '0', 'LINE',
        '8', 'DESIGN_DOMAIN',
        '62', '8',
        '10', x1.toFixed(3),
        '20', y1.toFixed(3),
        '30', '0.0',
        '11', x2.toFixed(3),
        '21', y2.toFixed(3),
        '31', '0.0'
      );
    }

    // Marching-squares smoothed structural contour lines (Y flipped so CAD Y+ is up)
    for (const [x1, y1, x2, y2] of segments) {
      lines.push(
        '0', 'LINE',
        '8', 'TOPOLOGY_CONTOUR',
        '62', '4', // Cyan CAD layer color
        '10', x1.toFixed(3),
        '20', (totalH - y1).toFixed(3),
        '30', '0.0',
        '11', x2.toFixed(3),
        '21', (totalH - y2).toFixed(3),
        '31', '0.0'
      );
    }

    lines.push('0', 'ENDSEC', '0', 'EOF');
    return lines.join('\n');
  }

  /**
   * Export high-precision CAD Engineering Blueprint SVG
   */
  exportSVG(threshold = 0.48, scalePx = 10) {
    const w = this.nelx * scalePx;
    const h = this.nely * scalePx;
    const segments = this.extractIsoContourSegments(threshold, scalePx);

    const rects = [];
    for (let ey = 0; ey < this.nely; ey++) {
      for (let ex = 0; ex < this.nelx; ex++) {
        const r = this.rho[ey * this.nelx + ex];
        if (r >= threshold) {
          const alpha = Math.min(1, 0.3 + 0.7 * r).toFixed(2);
          rects.push(
            `<rect x="${ex * scalePx}" y="${ey * scalePx}" width="${scalePx + 0.3}" height="${scalePx + 0.3}" fill="rgba(26, 212, 196, ${alpha})" />`
          );
        }
      }
    }

    const segPaths = segments
      .map(([x1, y1, x2, y2]) => `M${x1.toFixed(2)},${y1.toFixed(2)}L${x2.toFixed(2)},${y2.toFixed(2)}`)
      .join(' ');

    return [
      `<?xml version="1.0" encoding="UTF-8"?>`,
      `<svg xmlns="http://www.w3.org/2000/svg" viewBox="-20 -20 ${w + 40} ${h + 60}" width="${w + 40}" height="${h + 60}">`,
      `  <rect x="-20" y="-20" width="${w + 40}" height="${h + 60}" fill="#0a0e17"/>`,
      `  <rect x="0" y="0" width="${w}" height="${h}" fill="none" stroke="#26334d" stroke-width="1" stroke-dasharray="4 4"/>`,
      `  <g id="density-mesh">${rects.join('')}</g>`,
      `  <path id="iso-contour" d="${segPaths}" stroke="#f8fafc" stroke-width="1.6" stroke-linecap="round" fill="none"/>`,
      `  <text x="0" y="${h + 24}" fill="#94a3b8" font-family="monospace" font-size="12">AETHER-FORGE SIMP TOPOLOGY | MESH ${this.nelx}x${this.nely} | ITER ${this.iteration} | COMPLIANCE ${this.compliance.toFixed(2)} | VF ${(this.params.volfrac * 100).toFixed(0)}%</text>`,
      `</svg>`,
    ].join('\n');
  }
}
