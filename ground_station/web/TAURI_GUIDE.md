# Shipping SARX Ground Station with Tauri v2

This React + TypeScript + Vite app (`ground_station/web/`) is intentionally architected to wrap cleanly inside **Tauri v2** for a single native desktop executable (`.exe` / `.msi` / `.AppImage`).

## Why the Architecture Is Already Tauri-Ready

1. **Single transport boundary:** Every backend call goes through [`src/services/bridgeApi.ts`](src/services/bridgeApi.ts). Nothing in the UI imports Node APIs or Tkinter.
2. **Runtime detection:** `isTauriRuntime()` detects `window.__TAURI_INTERNALS__`.
3. **Configurable endpoints:** Override `VITE_BRIDGE_URL` and `VITE_BRIDGE_WS_URL` at build time if ports change.
4. **Zero extra Python framework:** [`../bridge_server.py`](../bridge_server.py) uses only stdlib HTTP + `websockets` + existing `ground_station/requirements.txt`, so bundling it with PyInstaller produces a small standalone sidecar binary.
5. **Offline-friendly field map:** [`src/components/TacticalMap.tsx`](src/components/TacticalMap.tsx) includes an `Offline` grid base layer so missions still render boundaries, waypoints, drone position, and survivors with zero internet.

## Recommended Packaging Path (Fastest & Safest)

Keep the proven Python MAVLink/TUNNEL/OpenCV engine as a **Tauri Sidecar** so `common/remote_cmd_codec.py` and `pi_scripts/kml_coverage.py` remain the single source of truth (zero drift with `pi_cmd_bridge.py` and `scout_sweep.py`).

### Step 1: Install Rust + Tauri CLI
```powershell
# Install Rust via https://rustup.rs/
npm install --save-dev @tauri-apps/cli
npx tauri init
```
When prompted:
- Frontend dist dir: `dist`
- Dev server URL: `http://localhost:5173`
- Dev command: `npm run dev`
- Build command: `npm run build`

### Step 2: Bundle `bridge_server.py` as a Sidecar
```powershell
.venv\Scripts\pip.exe install pyinstaller
.venv\Scripts\pyinstaller.exe --onefile --name sarx-bridge-x86_64-pc-windows-msvc ^
  --paths common --paths pi_scripts ^
  ground_station\bridge_server.py
```
Move the output `.exe` into `ground_station/web/src-tauri/binaries/` and register it under `bundle.externalBin` in `src-tauri/tauri.conf.json`.

### Step 3: Auto-spawn & Kill the Sidecar in `src-tauri/src/lib.rs`
Use `tauri-plugin-shell` to spawn `sarx-bridge` when the app starts and kill the child process cleanly on window close so COM ports and UDP `14550` are always released immediately.

### Optional Future Migration: Pure Rust Backend
If you later want to drop the Python sidecar entirely, port these 4 functions from `bridge_server.py` into Tauri `#[tauri::command]` handlers and swap `src/services/bridgeApi.ts` to call `invoke(...)`:
- Serial COM-to-UDP splitter (`serialport` + `tokio::net::UdpSocket`)
- MAVLink v2 + `TUNNEL` `0x5243` codec (`mavlink` crate)
- KML boundary/grid preview (or keep a small WASM module)
- Camera capture (`nokhwa` or WebRTC `getUserMedia` directly in the WebView!)
