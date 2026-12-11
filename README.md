# AETHER-FORGE (`aether-forge`)

**Zero-Dependency Real-Time 2D Navier-Stokes CFD, Conjugate Heat Transfer & SIMP Structural Topology Optimization CAE Studio — with 1-Click Multi-Physics Coupling & AutoCAD `.DXF` Export**

[![Live Demo](https://img.shields.io/badge/Live_Demo-Cloudflare_Edge-22d3ee?style=for-the-badge&logo=cloudflare)](https://aether-forge.kerry90909.workers.dev)
[![Zero Dependencies](https://img.shields.io/badge/Dependencies-0_(Pure_ESM)-34d399?style=for-the-badge)](#architecture)
[![Runtime](https://img.shields.io/badge/Node.js-24+_Native_SQLite-f59e0b?style=for-the-badge&logo=nodedotjs)](#quick-start)
[![License: MIT](https://img.shields.io/badge/License-MIT-38bdf8?style=for-the-badge)](./LICENSE)

> **Try it live in your browser (60–144 FPS WebWorker):** **https://aether-forge.kerry90909.workers.dev**

---

| Subsonic Airfoil Wind Tunnel (`CFD`) | Bionic Topology $\rightarrow$ 90°C Conjugate Heat-Sink Test (`FEA -> CFD`) |
| :---: | :---: |
| ![NACA 2412 Wind Tunnel](./docs/wind-tunnel-airfoil.png) | ![SIMP Bionic Topology Coupled in Thermal Wind Tunnel](./docs/coupled-topology-thermal.png) |

---

## Why AetherForge?

Most browser fluid demos are visual smoke toys without engineering units, solid boundary forces, or thermal coupling; most web topology-optimization demos stop at a pixelated density grid.

**AetherForge** unifies both numerical worlds from first-principles PDEs in **~2,200 lines of pure, zero-dependency JavaScript (`Float32Array` / `Float64Array`)**:

1. **Incompressible Navier-Stokes + Conjugate Heat Transfer (`core/cfd.mjs`)**
   - **Staggered Marker-and-Cell (MAC) Grid**: Eliminates pressure checkerboarding across $200 \times 100$ cells at **150+ physics substeps/sec**.
   - **Red-Black Successive Over-Relaxation (SOR, $\omega = 1.76$)**: Solves the Pressure Poisson projection $\nabla^2 p = \frac{\rho}{\Delta t}\nabla\cdot\mathbf{u}^*$ for discrete mass conservation ($\nabla\cdot\mathbf{u} = 0$).
   - **Vorticity Confinement + Boussinesq Thermal Buoyancy**: Captures Kármán vortex streets, boundary-layer separation, HEPA laminar cleanroom jets, and heated pin-fin plumes.
   - **Parametric 4-Digit NACA Airfoil & Polar Sweep**: Rotate any NACA airfoil (e.g., `2412`, `0015`, `4415`) live in the wind tunnel, or run a headless `-8°` to `+16°` polar sweep computing $C_L(\alpha)$, $C_D(\alpha)$, and peak cruise $L/D$.

2. **Matrix-Free Q4 Finite Element Elasticity & SIMP Topology Optimization (`core/fea.mjs`)**
   - **Exact $2\times 2$ Gauss-Legendre Quadrature Q4 Plane-Stress Elements**: Solved via **Matrix-Free Jacobi-Preconditioned Conjugate Gradient (PCG)** with warm-starting (~28 ms per SIMP design iteration on 4,290+ DOFs, zero sparse-matrix GC churn).
   - **Mesh-Independent Sensitivity Filter + Optimality Criteria (OC)**: Evolves bionic load-bearing trusses around keep-out bore holes while evaluating live **Von Mises equivalent stress** ($\sigma_{\text{VM}}$).
   - **1-Click Cross-Physics Coupling**: Inject your freshly evolved SIMP structure directly into the CFD Wind Tunnel as either an aerodynamic solid or a $90^\circ\text{C}$ conjugate heat sink!
   - **Industrial CAD Export**: Marching-Squares iso-contour extraction exports universal **AutoCAD R12 `.DXF`** (opens directly in AutoCAD, SolidWorks, Rhino, FreeCAD) and vector **`.SVG`** blueprints.

3. **Isomorphic Dual-Mode Full-Stack (`Node 24 SQLite` $\leftrightarrow$ `Zero-Backend Edge Static`)**
   - Runs locally with **Node.js 24 native `node:sqlite` (WAL mode)** for persistent blueprint & sweep archives, **or** runs 100% serverlessly on any static CDN (Cloudflare Workers Static Assets, GitHub Pages, Netlify) via dedicated WebWorker + `localStorage`.

---

## 中文简介

**AETHER-FORGE** 是一套**零外部第三方 NPM 依赖**、从底层偏微分方程 (PDE) 与矩阵自由有限元线性代数完全原生手写的浏览器实时 CAE 仿真与 CAD 出图工作台：

- **CFD 流体与共轭传热风洞**：交错 MAC 网格 + 红黑超松弛压力泊松求解 + 涡量保持 + Boussinesq 热浮力耦合，内置 **NACA 2412 亚音速翼型、芯片交错针肋散热器、医疗洁净室 FFU 新风排热、卡门涡街双圆柱干涉** 等场景，支持鼠标实时手绘壁面、热源、冷源与射流风口。
- **FEA 结构拓扑寻优与多物理场耦合**：矩阵自由 PCG 求解 Q4 平面应力有限元网格，毫秒级演化仿生轻量化结构；支持**一键将拓扑优化结果丢入 CFD 风洞测试散热与风阻**，并支持直接导出标准 **AutoCAD `.DXF` 工程图纸**与 `.SVG` 蓝图。

👉 **在线直接体验**：https://aether-forge.kerry90909.workers.dev

---

## Quick Start / 本地快速运行

Requires **Node.js 22.5+** (recommended **Node.js 24+** for built-in `node:sqlite`). Zero `npm install` needed!

```bash
# 1. Start the full-stack CAE Studio server (http://127.0.0.1:4580)
npm start

# 2. Run the automated PDE, FEA stiffness, DXF export & REST API test suite
npm test

# 3. Run headless numerical throughput & airfoil polar sweep benchmarks
npm run benchmark

# 4. Build pure-static CDN bundle (./dist) & deployment archives (./release)
npm run build
```

On Windows, you can also double-click `start.bat` to launch the server and open the workbench automatically.

---

## Architecture

```text
aether-forge/
├── core/
│   ├── cfd.mjs         # Staggered-MAC Navier-Stokes, Thermal CHT, NACA generator & Polar Sweep
│   ├── fea.mjs         # Q4 Matrix-Free Jacobi-PCG FEA, SIMP OC optimizer, Marching-Squares DXF/SVG
│   ├── colormaps.mjs   # Precomputed 256-entry perceptual scientific colormaps (Turbo, Thermal, Stress)
│   └── presets.mjs     # 7 aerospace, semiconductor cooling, cleanroom HVAC & structural presets
├── public/
│   ├── index.html      # Industrial dark-mode 3-column CAE instrument UI
│   ├── styles.css      # Responsive high-DPI workbench layout
│   ├── sim-worker.mjs  # Dedicated WebWorker running CFD & FEA off the main thread
│   └── app.mjs         # Bilinear field shader, 3,200 Lagrangian particles, oscilloscope & WebAudio synth
├── server/
│   ├── app.mjs         # Zero-dependency Node HTTP/REST server + headless batch CFD/FEA endpoints
│   └── db.mjs          # Native `node:sqlite` (WAL) persistence for blueprints & polar sweeps
├── tests/
│   └── aether-forge.test.mjs # 7 end-to-end physics, finite-element, CAD & API verification tests
├── cli.mjs             # Headless CLI numerical benchmark & DXF generator
└── build.mjs           # Static CDN packager (.mjs -> .js normalization) & Docker/ZIP builder
```

## License

Released under the [MIT License](./LICENSE).
