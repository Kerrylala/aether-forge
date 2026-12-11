/**
 * AetherForge Production Packager (`npm run build`)
 *
 * Outputs:
 *  1. ./dist/                                 — Pure static zero-backend web bundle (.js normalized for universal CDN/OSS compatibility)
 *  2. ./release/aether-forge-static-web.zip   — Root-level index.html ZIP ready for 10-second drag & drop onto Cloudflare Pages / Netlify Drop
 *  3. ./release/aether-forge-fullstack.zip    — Full-stack Node 24 + SQLite + Docker source bundle for VPS / Cloud Containers
 */

import fs from 'node:fs';
import path from 'node:path';
import { execFileSync } from 'node:child_process';
import { fileURLToPath } from 'node:url';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const DIST_DIR = path.join(__dirname, 'dist');
const RELEASE_DIR = path.join(__dirname, 'release');

function cleanDir(dir) {
  fs.rmSync(dir, { recursive: true, force: true });
  fs.mkdirSync(dir, { recursive: true });
}

function rewriteMjsToJs(content) {
  return content
    .replace(/(\.\/core\/[a-zA-Z0-9_-]+)\.mjs/g, '$1.js')
    .replace(/(\.\/[a-zA-Z0-9_-]+)\.mjs/g, '$1.js');
}

console.log('============================================================');
console.log('  AETHER-FORGE | Building Production Web & Cloud Packages');
console.log('============================================================');

// 1. Build ./dist pure static site (converting .mjs -> .js so every CDN/OSS/Nginx serves correct JS MIME type)
cleanDir(DIST_DIR);
fs.mkdirSync(path.join(DIST_DIR, 'core'), { recursive: true });

// Copy & normalize core/*.mjs -> dist/core/*.js
for (const file of fs.readdirSync(path.join(__dirname, 'core'))) {
  if (!file.endsWith('.mjs')) continue;
  const src = fs.readFileSync(path.join(__dirname, 'core', file), 'utf8');
  const outName = file.replace(/\.mjs$/, '.js');
  fs.writeFileSync(path.join(DIST_DIR, 'core', outName), rewriteMjsToJs(src), 'utf8');
}

// Copy & normalize public/* -> dist/*
for (const file of fs.readdirSync(path.join(__dirname, 'public'))) {
  const srcPath = path.join(__dirname, 'public', file);
  const raw = fs.readFileSync(srcPath, 'utf8');
  if (file.endsWith('.mjs')) {
    const outName = file.replace(/\.mjs$/, '.js');
    fs.writeFileSync(path.join(DIST_DIR, outName), rewriteMjsToJs(raw), 'utf8');
  } else if (file === 'index.html') {
    fs.writeFileSync(path.join(DIST_DIR, file), rewriteMjsToJs(raw), 'utf8');
  } else {
    fs.writeFileSync(path.join(DIST_DIR, file), raw, 'utf8');
  }
}

// Add static hosting metadata files (_headers for Cloudflare/Netlify, .nojekyll for GitHub Pages)
fs.writeFileSync(
  path.join(DIST_DIR, '_headers'),
  `/*\n  X-Content-Type-Options: nosniff\n/*.js\n  Content-Type: text/javascript; charset=utf-8\n`,
  'utf8'
);
fs.writeFileSync(path.join(DIST_DIR, '.nojekyll'), '', 'utf8');

console.log('[1/3] Built pure-static bundle -> ./dist/');

// 2. Create ZIP archives in ./release/ using Windows built-in tar/Compress-Archive
cleanDir(RELEASE_DIR);

const staticZip = path.join(RELEASE_DIR, 'aether-forge-static-web.zip');
const fullstackZip = path.join(RELEASE_DIR, 'aether-forge-fullstack.zip');

// Important: Cloudflare Pages & Netlify Drop require index.html at the ROOT of the zip!
execFileSync('tar.exe', ['-a', '-c', '-f', staticZip, '-C', DIST_DIR, 'index.html', 'styles.css', 'app.js', 'sim-worker.js', 'core', '_headers', '.nojekyll']);
console.log(`[2/3] Packaged drag-and-drop static ZIP -> ${staticZip} (${(fs.statSync(staticZip).size / 1024).toFixed(1)} KB)`);

execFileSync('tar.exe', [
  '-a', '-c', '-f', fullstackZip,
  '-C', __dirname,
  'package.json',
  'Dockerfile',
  'README.md',
  'start.bat',
  'cli.mjs',
  'build.mjs',
  'core',
  'public',
  'server',
  'tests',
]);
console.log(`[3/3] Packaged full-stack Node 24 + Docker ZIP -> ${fullstackZip} (${(fs.statSync(fullstackZip).size / 1024).toFixed(1)} KB)`);
console.log('\n[READY] All deployment artifacts built successfully.');
