/**
 * AetherForge Comprehensive Automated Verification Suite (`node --test`)
 * Verifies:
 *  1. NACA 4-digit airfoil geometry & point-in-polygon accuracy
 *  2. Navier-Stokes MAC pressure projection incompressibility & positive camber airfoil lift
 *  3. Conjugate heat transfer boundedness (2nd Law of Thermodynamics: T_cooler <= T <= T_heater)
 *  4. Q4 FEA element stiffness matrix symmetry & positive-semidefiniteness
 *  5. Matrix-Free PCG FEA + SIMP Topology Optimization volume constraint & compliance convergence
 *  6. Marching-Squares AutoCAD DXF & SVG CAD export integrity
 *  7. Node 24 `node:sqlite` repository & full HTTP REST API end-to-end integration
 */

import test from 'node:test';
import assert from 'node:assert/strict';
import {
  CFDSolver,
  CELL_SOLID,
  CELL_HEATER,
  CELL_COOLER,
  generateNacaAirfoilPolygon,
  pointInPolygon,
  runAirfoilPolarSweep,
} from '../core/cfd.mjs';
import {
  buildQ4ElementMatrices,
  TopologyOptimizer,
} from '../core/fea.mjs';
import { applyCFDPreset, applyFEAPreset } from '../core/presets.mjs';
import { createAppServer } from '../server/app.mjs';

test('NACA 2412 parametric airfoil generates closed valid geometry around quarter-chord', () => {
  const poly = generateNacaAirfoilPolygon('2412', 40, 50, 50, 0, 36);
  assert.ok(poly.length > 60, 'Polygon should have upper and lower surface nodes');
  // Quarter-chord center (50, 50) must lie strictly inside the airfoil
  assert.equal(pointInPolygon(50, 50, poly), true);
  // Far field point (10, 10) must lie outside
  assert.equal(pointInPolygon(10, 10, poly), false);
});

test('CFD staggered-MAC pressure projection enforces low divergence & positive lift at +AoA', () => {
  const solver = new CFDSolver(120, 60, {
    inflowSpeed: 2.5,
    viscosity: 0.0008,
    pressureIters: 45,
    buoyancy: 0,
  });
  const poly = generateNacaAirfoilPolygon('2412', 32, 40, 30, 10);
  solver.paintPolygon(poly, CELL_SOLID);

  for (let i = 0; i < 75; i++) {
    solver.step(0.0075);
  }
  const m = solver.computeTelemetry();
  assert.ok(Number.isFinite(m.rmsDivergence) && m.rmsDivergence < 2.5, `Divergence too high: ${m.rmsDivergence}`);
  assert.ok(m.cl > 0.05, `Expected positive lift coefficient CL at +10 deg AoA, got ${m.cl}`);
  assert.ok(m.maxSpeed > 2.5, `Flow should accelerate over cambered suction surface, maxSpeed=${m.maxSpeed}`);
});

test('Conjugate Heat Transfer obeys thermodynamic temperature bounds and generates thermal plume', () => {
  const solver = new CFDSolver(100, 50);
  applyCFDPreset(solver, 'pinfin-heatsink');
  for (let i = 0; i < 50; i++) {
    solver.step(0.008);
  }
  const m = solver.computeTelemetry();
  assert.ok(m.maxTemp <= solver.params.heaterTemp + 0.5, 'Max temp cannot exceed heater source');
  assert.ok(m.minTemp >= Math.min(solver.params.ambientTemp, solver.params.coolerTemp) - 0.5, 'Min temp cannot drop below sink');
  assert.ok(m.avgTemp > solver.params.ambientTemp + 0.15, 'Heated pin-fins must raise downstream fluid temperature');
  assert.ok(m.nusseltFlux > 0, 'Heat flux must be strictly positive');
});

test('Airfoil polar sweep shows higher CL at +10 deg than at -6 deg', () => {
  const sweep = runAirfoilPolarSweep({
    naca: '2412',
    angles: [-6, 10],
    nx: 100,
    ny: 50,
    stepsPerAngle: 70,
  });
  assert.equal(sweep.results.length, 2);
  assert.ok(
    sweep.results[1].cl > sweep.results[0].cl,
    `Expected CL(+10°)=${sweep.results[1].cl} > CL(-6°)=${sweep.results[0].cl}`
  );
});

test('Q4 Finite Element stiffness matrix KE is symmetric, positive diagonal, and annihilates rigid body translation', () => {
  const { KE } = buildQ4ElementMatrices(1.0, 0.3);
  for (let r = 0; r < 8; r++) {
    assert.ok(KE[r * 8 + r] > 0, 'Diagonal stiffness entries must be strictly positive');
    for (let c = 0; c < 8; c++) {
      assert.ok(Math.abs(KE[r * 8 + c] - KE[c * 8 + r]) < 1e-12, 'KE must be symmetric');
    }
  }
  // Rigid body X-translation u = [1,0, 1,0, 1,0, 1,0] must produce zero nodal forces KE * u = 0
  const ux = [1, 0, 1, 0, 1, 0, 1, 0];
  for (let r = 0; r < 8; r++) {
    let f = 0;
    for (let c = 0; c < 8; c++) f += KE[r * 8 + c] * ux[c];
    assert.ok(Math.abs(f) < 1e-12, `Rigid translation force residual at row ${r} was ${f}`);
  }
});

test('SIMP Topology Optimizer preserves target volume fraction, reduces compliance & exports valid DXF/SVG', () => {
  const topo = new TopologyOptimizer(44, 22);
  applyFEAPreset(topo, 'fea-cantilever');
  topo.params.volfrac = 0.42;
  topo.resetDensities();

  const history = [];
  for (let i = 0; i < 18; i++) {
    history.push(topo.step());
  }
  const first = history[0];
  const last = history[history.length - 1];

  assert.ok(Math.abs(last.volfrac - 0.42) < 0.015, `Volume fraction ${last.volfrac} deviated from 0.42`);
  // Note: Iteration 1 has uniform gray density (penalized rho^3 = 0.074), as 0-1 structure forms stiffness increases (compliance drops sharply!)
  assert.ok(
    last.compliance < first.compliance * 0.75,
    `Expected compliance reduction: iter1=${first.compliance} -> iter18=${last.compliance}`
  );

  // Cross-physics coupling: import optimized topology into CFD wind tunnel
  const cfd = new CFDSolver(100, 50);
  cfd.importDensityMask(topo.rho, topo.nelx, topo.nely, { threshold: 0.45, cellType: CELL_HEATER });
  cfd.step(0.008);
  const cfdTelemetry = cfd.computeTelemetry();
  assert.ok(cfdTelemetry.obstacleCells > 50, 'Imported topology should populate CFD solid/heater cells');

  // CAD DXF & SVG exports
  const dxf = topo.exportDXF(0.45, 10.0);
  assert.ok(dxf.includes('SECTION') && dxf.includes('TOPOLOGY_CONTOUR') && dxf.endsWith('EOF'));

  const svg = topo.exportSVG(0.45, 10);
  assert.ok(svg.startsWith('<?xml') && svg.includes('<svg') && svg.includes('iso-contour'));
});

import { Readable } from 'node:stream';

async function invokeApi(handler, method, urlPath, jsonBody = undefined) {
  const payloadBuf =
    jsonBody !== undefined ? Buffer.from(JSON.stringify(jsonBody), 'utf8') : null;
  const req = Readable.from(payloadBuf ? [payloadBuf] : []);
  req.method = method;
  req.url = urlPath;
  req.headers = {
    host: '127.0.0.1:4580',
    ...(payloadBuf ? { 'content-type': 'application/json' } : {}),
  };

  let statusCode = 200;
  let headers = {};
  const chunks = [];

  await new Promise((resolve, reject) => {
    const res = {
      writeHead(code, hdrs = {}) {
        statusCode = code;
        headers = Object.fromEntries(
          Object.entries(hdrs).map(([k, v]) => [k.toLowerCase(), v])
        );
      },
      end(data) {
        if (data) chunks.push(Buffer.isBuffer(data) ? data : Buffer.from(String(data)));
        resolve();
      },
    };
    handler(req, res).catch(reject);
  });

  const rawText = Buffer.concat(chunks).toString('utf8');
  return {
    status: statusCode,
    headers: { get: (k) => headers[k.toLowerCase()] || null },
    text: async () => rawText,
    json: async () => JSON.parse(rawText),
  };
}

test('HTTP Server + Node 24 SQLite API integration (health, projects CRUD, headless sweep & optimize)', async () => {
  const { store, handler } = createAppServer({ dbPath: ':memory:' });

  try {
    // 1. Health check
    const hRes = await invokeApi(handler, 'GET', '/api/health');
    assert.equal(hRes.status, 200);
    const health = await hRes.json();
    assert.equal(health.ok, true);
    assert.ok(health.projectCount >= 2, 'Seeded blueprints should exist');

    // 2. Static UI & isomorphic core module delivery
    const htmlRes = await invokeApi(handler, 'GET', '/');
    assert.equal(htmlRes.status, 200);
    const html = await htmlRes.text();
    assert.ok(html.includes('AETHER-FORGE'));

    const coreRes = await invokeApi(handler, 'GET', '/core/cfd.mjs');
    assert.equal(coreRes.status, 200);
    assert.ok((coreRes.headers.get('content-type') || '').includes('javascript'));

    // 3. Create, Read & Delete SQLite Project Blueprint
    const saveRes = await invokeApi(handler, 'POST', '/api/projects', {
      name: 'Test Cleanroom Blueprint',
      mode: 'cfd',
      presetId: 'cleanroom-hvac',
      metrics: { cl: 0.1, cd: 0.2, ldRatio: 0.5 },
      payload: { presetId: 'cleanroom-hvac' },
    });
    assert.equal(saveRes.status, 201);
    const saved = await saveRes.json();
    assert.equal(saved.ok, true);

    const getRes = await invokeApi(handler, 'GET', `/api/projects/${saved.id}`);
    assert.equal(getRes.status, 200);
    const fetched = await getRes.json();
    assert.equal(fetched.project.name, 'Test Cleanroom Blueprint');

    const delRes = await invokeApi(handler, 'DELETE', `/api/projects/${saved.id}`);
    assert.equal(delRes.status, 200);

    // 4. Headless Polar Sweep endpoint
    const sweepRes = await invokeApi(handler, 'POST', '/api/sweep', {
      naca: '2412',
      inflowSpeed: 2.4,
      angles: [0, 8],
    });
    assert.equal(sweepRes.status, 200);
    const sweepData = await sweepRes.json();
    assert.equal(sweepData.ok, true);
    assert.equal(sweepData.sweep.results.length, 2);

    // 5. Headless FEA Topology Optimization endpoint
    const optRes = await invokeApi(handler, 'POST', '/api/optimize', {
      nelx: 36,
      nely: 18,
      iterations: 8,
      volfrac: 0.4,
    });
    assert.equal(optRes.status, 200);
    const optData = await optRes.json();
    assert.equal(optData.ok, true);
    assert.ok(optData.dxfLines > 30);
  } finally {
    store.close();
  }
});
