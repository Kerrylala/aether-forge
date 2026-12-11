/**
 * AetherForge HTTP + REST CAE Server
 * Serves isomorphic `/core/*` physics modules, `/public/*` 60FPS workbench UI,
 * SQLite blueprint repository, and headless CFD/FEA batch solvers.
 */

import http from 'node:http';
import fs from 'node:fs/promises';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { createDatabase } from './db.mjs';
import { PRESET_CATALOG, applyFEAPreset } from '../core/presets.mjs';
import { runAirfoilPolarSweep } from '../core/cfd.mjs';
import { TopologyOptimizer } from '../core/fea.mjs';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const ROOT_DIR = path.resolve(__dirname, '..');
const PUBLIC_DIR = path.join(ROOT_DIR, 'public');
const CORE_DIR = path.join(ROOT_DIR, 'core');
const DEFAULT_DB_PATH = path.join(ROOT_DIR, 'data', 'aether-forge.sqlite');

const MIME_TYPES = {
  '.html': 'text/html; charset=utf-8',
  '.css': 'text/css; charset=utf-8',
  '.mjs': 'text/javascript; charset=utf-8',
  '.js': 'text/javascript; charset=utf-8',
  '.json': 'application/json; charset=utf-8',
  '.svg': 'image/svg+xml',
  '.dxf': 'application/dxf; charset=utf-8',
  '.ico': 'image/x-icon',
};

function sendJson(res, status, data) {
  const body = JSON.stringify(data);
  res.writeHead(status, {
    'Content-Type': 'application/json; charset=utf-8',
    'Cache-Control': 'no-store',
  });
  res.end(body);
}

async function readJsonBody(req, maxBytes = 4 * 1024 * 1024) {
  const chunks = [];
  let size = 0;
  for await (const chunk of req) {
    size += chunk.length;
    if (size > maxBytes) throw new Error('Payload too large');
    chunks.push(chunk);
  }
  const raw = Buffer.concat(chunks).toString('utf8');
  return raw ? JSON.parse(raw) : {};
}

export function createAppServer({ dbPath = DEFAULT_DB_PATH } = {}) {
  const store = createDatabase(dbPath);
  const startedAt = Date.now();

  const handler = async (req, res) => {
    try {
      const url = new URL(req.url || '/', `http://${req.headers.host || 'localhost'}`);
      const pathname = decodeURIComponent(url.pathname);

      // --- REST API ---
      if (pathname === '/api/health' && req.method === 'GET') {
        return sendJson(res, 200, {
          ok: true,
          service: 'AetherForge CAE Engine',
          nodeVersion: process.version,
          uptimeSec: Math.round((Date.now() - startedAt) / 1000),
          projectCount: store.listProjects().length,
          sweepCount: store.listSweeps().length,
        });
      }

      if (pathname === '/api/presets' && req.method === 'GET') {
        return sendJson(res, 200, { presets: PRESET_CATALOG });
      }

      if (pathname === '/api/projects' && req.method === 'GET') {
        return sendJson(res, 200, { projects: store.listProjects() });
      }

      if (pathname === '/api/projects' && req.method === 'POST') {
        const body = await readJsonBody(req);
        const id = store.saveProject(body);
        return sendJson(res, 201, { ok: true, id, project: store.getProject(id) });
      }

      if (pathname.startsWith('/api/projects/')) {
        const id = Number(pathname.slice('/api/projects/'.length));
        if (!Number.isFinite(id)) return sendJson(res, 400, { error: 'Invalid project ID' });
        if (req.method === 'GET') {
          const proj = store.getProject(id);
          return proj ? sendJson(res, 200, { project: proj }) : sendJson(res, 404, { error: 'Not found' });
        }
        if (req.method === 'DELETE') {
          const deleted = store.deleteProject(id);
          return sendJson(res, 200, { ok: deleted });
        }
      }

      if (pathname === '/api/sweeps' && req.method === 'GET') {
        return sendJson(res, 200, { sweeps: store.listSweeps() });
      }

      if (pathname === '/api/sweep' && req.method === 'POST') {
        const body = await readJsonBody(req);
        const naca = String(body.naca || '2412').replace(/\D/g, '').padStart(4, '0').slice(0, 4);
        const inflowSpeed = Math.max(0.5, Math.min(8.0, Number(body.inflowSpeed ?? 2.5)));
        const angles = Array.isArray(body.angles) && body.angles.length > 0
          ? body.angles.map(Number).slice(0, 15)
          : [-8, -4, 0, 4, 8, 12, 16];

        const t0 = performance.now();
        const sweepOut = runAirfoilPolarSweep({
          naca,
          angles,
          inflowSpeed,
          nx: 128,
          ny: 64,
          stepsPerAngle: 95,
        });
        const elapsedMs = Math.round(performance.now() - t0);
        const saved = store.saveSweep(sweepOut);
        return sendJson(res, 200, { ok: true, elapsedMs, sweep: saved });
      }

      if (pathname === '/api/optimize' && req.method === 'POST') {
        const body = await readJsonBody(req);
        const nelx = Math.max(20, Math.min(100, Number(body.nelx ?? 56)));
        const nely = Math.max(12, Math.min(60, Number(body.nely ?? 28)));
        const iterations = Math.max(1, Math.min(80, Number(body.iterations ?? 25)));
        const presetId = body.presetId || 'fea-cantilever';

        const t0 = performance.now();
        const topo = new TopologyOptimizer(nelx, nely);
        applyFEAPreset(topo, presetId);
        if (body.volfrac != null) {
          topo.params.volfrac = Math.max(0.1, Math.min(0.85, Number(body.volfrac)));
          topo.resetDensities();
        }
        let lastMetrics = null;
        for (let i = 0; i < iterations; i++) {
          lastMetrics = topo.step();
        }
        const elapsedMs = Math.round(performance.now() - t0);
        return sendJson(res, 200, {
          ok: true,
          elapsedMs,
          nelx,
          nely,
          metrics: lastMetrics,
          dxfLines: topo.exportDXF().split('\n').length,
        });
      }

      // --- Static Isomorphic Core & Frontend Assets ---
      let filePath = null;
      if (pathname.startsWith('/core/')) {
        const rel = pathname.slice('/core/'.length);
        const candidate = path.resolve(CORE_DIR, rel);
        if (candidate.startsWith(CORE_DIR)) filePath = candidate;
      } else {
        const rel = pathname === '/' ? 'index.html' : pathname.slice(1);
        const candidate = path.resolve(PUBLIC_DIR, rel);
        if (candidate.startsWith(PUBLIC_DIR)) filePath = candidate;
      }

      if (!filePath) {
        return sendJson(res, 403, { error: 'Forbidden' });
      }

      const data = await fs.readFile(filePath);
      const ext = path.extname(filePath).toLowerCase();
      res.writeHead(200, {
        'Content-Type': MIME_TYPES[ext] || 'application/octet-stream',
        'Cache-Control': 'no-cache',
      });
      res.end(data);
    } catch (err) {
      if (err && err.code === 'ENOENT') {
        return sendJson(res, 404, { error: 'Resource not found' });
      }
      console.error('[AetherForge Error]', err);
      return sendJson(res, 500, { error: err.message || 'Internal server error' });
    }
  };
  const server = http.createServer(handler);

  server.on('close', () => {
    try {
      store.close();
    } catch {}
  });

  return { server, store, handler };
}

// Direct CLI execution entrypoint
const isMain =
  process.argv[1] && path.resolve(process.argv[1]) === fileURLToPath(import.meta.url);

if (isMain) {
  const port = Number(process.env.PORT || 4580);
  const host = process.env.HOST || '127.0.0.1';
  const { server } = createAppServer();
  server.listen(port, host, () => {
    console.log(`\n============================================================`);
    console.log(`  AETHER-FORGE | Real-Time CFD, Thermal & SIMP FEA Studio`);
    console.log(`  Workbench URL : http://${host}:${port}`);
    console.log(`  Runtime       : Node.js ${process.version} (Native SQLite WAL)`);
    console.log(`============================================================\n`);
  });
}
