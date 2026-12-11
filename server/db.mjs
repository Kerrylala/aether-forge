/**
 * AetherForge Persistence Layer — Built on Node 24 native `node:sqlite`
 * Zero external binary compilation required.
 */

import { DatabaseSync } from 'node:sqlite';
import fs from 'node:fs';
import path from 'node:path';

export function createDatabase(dbPath) {
  if (dbPath !== ':memory:') {
    fs.mkdirSync(path.dirname(dbPath), { recursive: true });
  }

  const db = new DatabaseSync(dbPath);
  db.exec(`
    PRAGMA journal_mode = WAL;
    CREATE TABLE IF NOT EXISTS projects (
      id INTEGER PRIMARY KEY AUTOINCREMENT,
      name TEXT NOT NULL,
      mode TEXT NOT NULL,
      preset_id TEXT,
      summary TEXT,
      metrics_json TEXT NOT NULL,
      payload_json TEXT NOT NULL,
      created_at TEXT NOT NULL DEFAULT (datetime('now'))
    );

    CREATE TABLE IF NOT EXISTS sweeps (
      id INTEGER PRIMARY KEY AUTOINCREMENT,
      naca TEXT NOT NULL,
      inflow_speed REAL NOT NULL,
      best_aoa REAL NOT NULL,
      best_ld REAL NOT NULL,
      results_json TEXT NOT NULL,
      created_at TEXT NOT NULL DEFAULT (datetime('now'))
    );
  `);

  const countRow = db.prepare('SELECT COUNT(*) AS cnt FROM projects').get();
  if (countRow.cnt === 0) {
    const insert = db.prepare(`
      INSERT INTO projects (name, mode, preset_id, summary, metrics_json, payload_json)
      VALUES (?, ?, ?, ?, ?, ?)
    `);
    insert.run(
      'NACA-2412 巡航攻角基准 (AoA 8°)',
      'cfd',
      'naca-airfoil',
      '亚音速翼型气动基准存档 | Re ≈ 1680',
      JSON.stringify({ cl: 0.842, cd: 0.148, ldRatio: 5.689, reynolds: 1680 }),
      JSON.stringify({ presetId: 'naca-airfoil', airfoil: { naca: '2412', aoa: 8, inflowSpeed: 2.5 } })
    );
    insert.run(
      '航空带孔悬臂梁 (VF 40% 拓扑基准)',
      'fea',
      'fea-cantilever',
      'SIMP 变密度法 40% 体积分数轻量化构型',
      JSON.stringify({ iteration: 45, compliance: 68.4, volfrac: 0.4 }),
      JSON.stringify({ presetId: 'fea-cantilever', params: { volfrac: 0.4, penal: 3.0, rmin: 1.8 } })
    );
  }

  return {
    db,
    listProjects() {
      const rows = db
        .prepare(
          'SELECT id, name, mode, preset_id, summary, metrics_json, created_at FROM projects ORDER BY id DESC LIMIT 50'
        )
        .all();
      return rows.map((r) => ({
        id: r.id,
        name: r.name,
        mode: r.mode,
        presetId: r.preset_id,
        summary: r.summary,
        metrics: JSON.parse(r.metrics_json || '{}'),
        createdAt: r.created_at,
      }));
    },

    getProject(id) {
      const r = db.prepare('SELECT * FROM projects WHERE id = ?').get(id);
      if (!r) return null;
      return {
        id: r.id,
        name: r.name,
        mode: r.mode,
        presetId: r.preset_id,
        summary: r.summary,
        metrics: JSON.parse(r.metrics_json || '{}'),
        payload: JSON.parse(r.payload_json || '{}'),
        createdAt: r.created_at,
      };
    },

    saveProject({ name, mode, presetId = '', summary = '', metrics = {}, payload = {} }) {
      const stmt = db.prepare(`
        INSERT INTO projects (name, mode, preset_id, summary, metrics_json, payload_json)
        VALUES (?, ?, ?, ?, ?, ?)
      `);
      const res = stmt.run(
        String(name || '未命名工程方案').slice(0, 80),
        String(mode || 'cfd'),
        String(presetId || ''),
        String(summary || '').slice(0, 200),
        JSON.stringify(metrics),
        JSON.stringify(payload)
      );
      return Number(res.lastInsertRowid);
    },

    deleteProject(id) {
      const res = db.prepare('DELETE FROM projects WHERE id = ?').run(id);
      return res.changes > 0;
    },

    saveSweep({ naca, inflowSpeed, results }) {
      let best = results[0] || { aoa: 0, ld: 0 };
      for (const item of results) {
        if (item.ld > best.ld) best = item;
      }
      const stmt = db.prepare(`
        INSERT INTO sweeps (naca, inflow_speed, best_aoa, best_ld, results_json)
        VALUES (?, ?, ?, ?, ?)
      `);
      const res = stmt.run(
        String(naca),
        Number(inflowSpeed),
        Number(best.aoa),
        Number(best.ld),
        JSON.stringify(results)
      );
      return {
        id: Number(res.lastInsertRowid),
        naca,
        inflowSpeed,
        bestAoA: best.aoa,
        bestLD: best.ld,
        results,
      };
    },

    listSweeps() {
      return db
        .prepare('SELECT id, naca, inflow_speed, best_aoa, best_ld, results_json, created_at FROM sweeps ORDER BY id DESC LIMIT 20')
        .all()
        .map((r) => ({
          id: r.id,
          naca: r.naca,
          inflowSpeed: r.inflow_speed,
          bestAoA: r.best_aoa,
          bestLD: r.best_ld,
          results: JSON.parse(r.results_json || '[]'),
          createdAt: r.created_at,
        }));
    },

    close() {
      db.close();
    },
  };
}
