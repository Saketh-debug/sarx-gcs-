@echo off
title SARX Ground Station (Web UI + Bridge)
cd /d "%~dp0.."

if not exist ".venv\Scripts\python.exe" (
  echo [ERROR] .venv\Scripts\python.exe not found.
  pause
  exit /b 1
)

echo Starting SARX Python Bridge (HTTP :8765 / WS :8766)...
start "SARX Bridge Server" cmd /k ".venv\Scripts\python.exe ground_station\bridge_server.py"

timeout /t 2 /nobreak >nul

if exist "ground_station\web\dist\index.html" (
  echo Opening production UI at http://127.0.0.1:8765/
  start "" "http://127.0.0.1:8765/"
) else (
  echo Starting Vite dev server at http://127.0.0.1:5173/
  start "SARX Web UI" cmd /k "cd ground_station\web && npm run dev"
  timeout /t 2 /nobreak >nul
  start "" "http://127.0.0.1:5173/"
)
