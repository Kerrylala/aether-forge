@echo off
chcp 65001 >nul
title AETHER-FORGE CAE Studio
cd /d "%~dp0"
echo ============================================================
echo   Starting AETHER-FORGE Real-Time CFD, Thermal ^& FEA Studio
echo   Opening browser at http://127.0.0.1:4580 ...
echo ============================================================
start "" "http://127.0.0.1:4580"
node server/app.mjs
pause
