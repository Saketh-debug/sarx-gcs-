import type {
  BootstrapResponse,
  BridgeEvent,
  FlagValues,
  KmlPreview,
  LogSessionStatus,
  PortInfo,
  TileCacheStats,
  TileRegionEstimate,
} from '../types';

/**
 * Tauri-ready backend transport abstraction.
 *
 * - In browser dev mode: talks to local Python bridge_server.py over HTTP (8765) + WS (8766).
 * - In a future Tauri v2 desktop build: set VITE_BRIDGE_URL / VITE_BRIDGE_WS_URL to point
 *   at the bundled PyInstaller sidecar, OR replace these methods with `@tauri-apps/api/core`
 *   `invoke(...)` calls if migrating serial/MAVLink to Rust.
 */
const DEFAULT_HTTP =
  typeof window !== 'undefined' && window.location.port === '8765'
    ? window.location.origin
    : 'http://127.0.0.1:8765';

const DEFAULT_WS = 'ws://127.0.0.1:8766';

export const BRIDGE_HTTP_URL: string = import.meta.env.VITE_BRIDGE_URL || DEFAULT_HTTP;
export const BRIDGE_WS_URL: string = import.meta.env.VITE_BRIDGE_WS_URL || DEFAULT_WS;

export function isTauriRuntime(): boolean {
  return typeof window !== 'undefined' && '__TAURI_INTERNALS__' in window;
}

async function request<T>(path: string, init?: RequestInit): Promise<T> {
  const res = await fetch(`${BRIDGE_HTTP_URL}${path}`, {
    ...init,
    headers: {
      'Content-Type': 'application/json',
      ...(init?.headers ?? {}),
    },
  });
  const data = await res.json().catch(() => ({}));
  if (!res.ok) {
    throw new Error(data?.error || `HTTP ${res.status}`);
  }
  return data as T;
}

export const bridgeApi = {
  getVideoStreamUrl(nonce: number): string {
    return `${BRIDGE_HTTP_URL}/api/video/stream?t=${nonce}`;
  },

  bootstrap(): Promise<BootstrapResponse> {
    return request<BootstrapResponse>('/api/bootstrap');
  },

  listPorts(): Promise<{ ports: PortInfo[] }> {
    return request<{ ports: PortInfo[] }>('/api/ports');
  },

  listFiles(): Promise<{ kml_files: string[]; target_files: string[] }> {
    return request<{ kml_files: string[]; target_files: string[] }>('/api/files');
  },

  connect(params: { port: string; baud: number; mp_udp_port: number; udp_mode: string }) {
    return request<{ ok: boolean; note: string }>('/api/connect', {
      method: 'POST',
      body: JSON.stringify(params),
    });
  },

  disconnect() {
    return request<{ ok: boolean }>('/api/disconnect', { method: 'POST' });
  },

  sendCommand(cmd_id: number, args_dict?: Record<string, unknown>, flags = 0, arg_text = '') {
    return request<{ ok: boolean }>('/api/command', {
      method: 'POST',
      body: JSON.stringify({ cmd_id, args_dict, flags, arg_text }),
    });
  },

  sendShell(cmd: string) {
    return request<{ ok: boolean }>('/api/shell', {
      method: 'POST',
      body: JSON.stringify({ cmd }),
    });
  },

  setServo(params: { channel: number; angle?: number; pwm?: number; label?: string }) {
    return request<{ ok: boolean; channel: number; pwm: number }>('/api/servo', {
      method: 'POST',
      body: JSON.stringify(params),
    });
  },

  previewKml(params: {
    kml: string;
    flags: FlagValues;
    home_lat?: number | null;
    home_lon?: number | null;
  }): Promise<KmlPreview> {
    return request<KmlPreview>('/api/kml/preview', {
      method: 'POST',
      body: JSON.stringify(params),
    });
  },

  uploadKml(filename: string, content_base64: string) {
    return request<{ ok: boolean; filename: string; uploaded_to_pi: boolean }>('/api/kml/upload', {
      method: 'POST',
      body: JSON.stringify({ filename, content_base64 }),
    });
  },

  uploadTargets(targets: { id: number; lat: number; lon: number }[], boundary_kml?: string) {
    return request<{ ok: boolean; count: number; dropped_ids?: number[] }>('/api/targets/upload', {
      method: 'POST',
      body: JSON.stringify(boundary_kml ? { targets, boundary_kml } : { targets }),
    });
  },

  scanVideo(backend: string) {
    return request<{ ok: boolean }>('/api/video/scan', {
      method: 'POST',
      body: JSON.stringify({ backend }),
    });
  },

  startVideo(params: { source: string; backend: string; width: number; height: number; hud: boolean }) {
    return request<{ ok: boolean }>('/api/video/start', {
      method: 'POST',
      body: JSON.stringify(params),
    });
  },

  setVideoHud(hud: boolean) {
    return request<{ ok: boolean }>('/api/video/hud', {
      method: 'POST',
      body: JSON.stringify({ hud }),
    });
  },

  stopVideo() {
    return request<{ ok: boolean }>('/api/video/stop', { method: 'POST' });
  },

  snapshotVideo() {
    return request<{ ok: boolean; path: string }>('/api/video/snapshot', { method: 'POST' });
  },

  getTileUrlTemplate(layer: 'satellite' | 'dark' | 'street', offlineOnly = false): string {
    return `${BRIDGE_HTTP_URL}/api/tiles/${layer}/{z}/{x}/{y}${offlineOnly ? '?offline_only=1' : ''}`;
  },

  getTileCacheStats(): Promise<TileCacheStats> {
    return request<TileCacheStats>('/api/tiles/cache_stats');
  },

  estimateTileRegion(params: {
    layer: 'satellite' | 'dark' | 'street';
    min_lat: number;
    max_lat: number;
    min_lon: number;
    max_lon: number;
    min_zoom: number;
    max_zoom: number;
  }): Promise<TileRegionEstimate> {
    return request<TileRegionEstimate>('/api/tiles/estimate', {
      method: 'POST',
      body: JSON.stringify(params),
    });
  },

  cacheTileRegion(params: {
    layer: 'satellite' | 'dark' | 'street';
    min_lat: number;
    max_lat: number;
    min_lon: number;
    max_lon: number;
    min_zoom: number;
    max_zoom: number;
    region_name: string;
  }) {
    return request<{ ok: boolean; total: number; region_name: string }>('/api/tiles/cache_region', {
      method: 'POST',
      body: JSON.stringify(params),
    });
  },

  cancelTileCache() {
    return request<{ ok: boolean }>('/api/tiles/cache_cancel', { method: 'POST' });
  },

  clearTileCache(layer?: 'satellite' | 'dark' | 'street'): Promise<TileCacheStats> {
    return request<TileCacheStats>('/api/tiles/cache_clear', {
      method: 'POST',
      body: JSON.stringify(layer ? { layer } : {}),
    });
  },

  getLogsStatus(): Promise<LogSessionStatus> {
    return request<LogSessionStatus>('/api/logs/status');
  },

  openLogsFolder(): Promise<{ ok: boolean; path: string }> {
    return request<{ ok: boolean; path: string }>('/api/logs/open_folder', {
      method: 'POST',
      body: JSON.stringify({}),
    });
  },

  connectEvents(
    onEvent: (ev: BridgeEvent) => void,
    onStateChange: (open: boolean) => void
  ): () => void {
    let closed = false;
    let ws: WebSocket | null = null;
    let timer: number | null = null;

    const open = () => {
      if (closed) return;
      try {
        ws = new WebSocket(BRIDGE_WS_URL);
      } catch {
        onStateChange(false);
        timer = window.setTimeout(open, 2000);
        return;
      }

      ws.onopen = () => onStateChange(true);
      ws.onmessage = (evt) => {
        try {
          const parsed = JSON.parse(String(evt.data)) as BridgeEvent;
          onEvent(parsed);
        } catch {
          // Ignore malformed frames
        }
      };
      ws.onerror = () => {
        ws?.close();
      };
      ws.onclose = () => {
        onStateChange(false);
        if (!closed) {
          timer = window.setTimeout(open, 2000);
        }
      };
    };

    open();
    return () => {
      closed = true;
      if (timer !== null) window.clearTimeout(timer);
      ws?.close();
    };
  },
};
