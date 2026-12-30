import { useCallback, useEffect, useRef, useState } from 'react';
import L from 'leaflet';
import {
  Maximize2,
  Minimize2,
  Crosshair,
  LocateFixed,
  Trash2,
  BatteryCharging,
  Satellite,
  ShieldAlert,
  ShieldCheck,
  CloudDownload,
  X,
  HardDrive,
} from 'lucide-react';
import type {
  KmlPreview,
  SurvivorEntry,
  TelemetryData,
  TileCacheJob,
  TileCacheStats,
  TileRegionEstimate,
} from '../types';
import { bridgeApi } from '../services/bridgeApi';
import { AttitudeHud } from './AttitudeHud';
import { fmtNum } from '../utils/format';

type BaseLayerId = 'satellite' | 'dark' | 'street' | 'offline';

interface TacticalMapProps {
  tlm: TelemetryData;
  trail: [number, number][];
  kmlPreview: KmlPreview | null;
  kmlLoading: boolean;
  kmlError: string | null;
  isScoutSweepSelected: boolean;
  isScoutSweepRunning: boolean;
  survivors: SurvivorEntry[];
  focusSurvivorId: number | null;
  expanded: boolean;
  wsOpen: boolean;
  tileJob: TileCacheJob | null;
  onToggleExpand: () => void;
  onClearTrail: () => void;
  onToggleSurvivorSend: (id: number) => void;
  onRemoveSurvivor: (id: number) => void;
  onNotify: (msg: string) => void;
}

const DEFAULT_CENTER: [number, number] = [17.51946, 78.36652]; // repo cricket ground

/** Create a crisp dark tactical canvas grid layer that ALWAYS renders offline. */
function createOfflineGridLayer(): L.GridLayer {
  const TacticalGrid = L.GridLayer.extend({
    createTile(coords: L.Coords) {
      const tile = document.createElement('canvas');
      const size = this.getTileSize();
      tile.width = size.x;
      tile.height = size.y;
      const ctx = tile.getContext('2d');
      if (ctx) {
        ctx.fillStyle = '#0d141c';
        ctx.fillRect(0, 0, size.x, size.y);

        // Minor 64px grid
        ctx.strokeStyle = 'rgba(148, 163, 184, 0.08)';
        ctx.lineWidth = 1;
        for (let p = 64; p < size.x; p += 64) {
          ctx.beginPath();
          ctx.moveTo(p + 0.5, 0);
          ctx.lineTo(p + 0.5, size.y);
          ctx.stroke();
          ctx.beginPath();
          ctx.moveTo(0, p + 0.5);
          ctx.lineTo(size.x, p + 0.5);
          ctx.stroke();
        }

        // Major tile border
        ctx.strokeStyle = 'rgba(56, 189, 248, 0.16)';
        ctx.strokeRect(0.5, 0.5, size.x - 1, size.y - 1);

        // Subtle tile coords for debugging / offline orientation
        ctx.fillStyle = 'rgba(148, 163, 184, 0.35)';
        ctx.font = '10px monospace';
        ctx.fillText(`z${coords.z} ${coords.x},${coords.y}`, 8, 16);
      }
      return tile;
    },
  });
  return new (TacticalGrid as unknown as new (opts?: L.GridLayerOptions) => L.GridLayer)({
    maxZoom: 22,
    zIndex: 0,
  });
}

function padBoundsMeters(
  minLat: number,
  maxLat: number,
  minLon: number,
  maxLon: number,
  padM: number
) {
  const midLat = (minLat + maxLat) * 0.5;
  const dLat = padM / 111132.0;
  const dLon = padM / Math.max(1000.0, 111412.0 * Math.cos((midLat * Math.PI) / 180));
  return {
    min_lat: minLat - dLat,
    max_lat: maxLat + dLat,
    min_lon: minLon - dLon,
    max_lon: maxLon + dLon,
  };
}

export function TacticalMap({
  tlm,
  trail,
  kmlPreview,
  kmlLoading,
  kmlError,
  isScoutSweepSelected,
  isScoutSweepRunning,
  survivors,
  focusSurvivorId,
  expanded,
  wsOpen,
  tileJob,
  onToggleExpand,
  onClearTrail,
  onToggleSurvivorSend,
  onRemoveSurvivor,
  onNotify,
}: TacticalMapProps) {
  const containerRef = useRef<HTMLDivElement>(null);
  const mapRef = useRef<L.Map | null>(null);
  const gridLayerRef = useRef<L.GridLayer | null>(null);
  const tileLayerRef = useRef<L.TileLayer | null>(null);
  const boundaryLayerRef = useRef<L.LayerGroup | null>(null);
  const wpLayerRef = useRef<L.LayerGroup | null>(null);
  const survivorLayerRef = useRef<L.LayerGroup | null>(null);
  const trailLineRef = useRef<L.Polyline | null>(null);
  const homeMarkerRef = useRef<L.Marker | null>(null);
  const droneMarkerRef = useRef<L.Marker | null>(null);
  const hasAutoFittedKmlRef = useRef<string>('');

  const [baseLayer, setBaseLayer] = useState<BaseLayerId>('satellite');
  const [followDrone, setFollowDrone] = useState(false);
  const [tileErrors, setTileErrors] = useState(0);

  // Offline region downloader UI state
  const [cacheOpen, setCacheOpen] = useState(false);
  const [cacheScope, setCacheScope] = useState<'kml' | 'view'>('kml');
  const [minZoom, setMinZoom] = useState(15);
  const [maxZoom, setMaxZoom] = useState(19);
  const [padM, setPadM] = useState(100);
  const [cacheStats, setCacheStats] = useState<TileCacheStats | null>(null);
  const [estimate, setEstimate] = useState<TileRegionEstimate | null>(null);
  const [estError, setEstError] = useState<string | null>(null);

  const hasKmlBounds =
    Boolean(kmlPreview) &&
    ((kmlPreview?.boundary?.length ?? 0) >= 2 || (kmlPreview?.waypoints?.length ?? 0) >= 2);

  // Initialize Leaflet map once
  useEffect(() => {
    if (!containerRef.current || mapRef.current) return;
    const map = L.map(containerRef.current, {
      center: DEFAULT_CENTER,
      zoom: 18,
      maxZoom: 22,
      zoomControl: true,
      attributionControl: true,
    });

    // Always-visible tactical grid base underneath every tile layer
    gridLayerRef.current = createOfflineGridLayer().addTo(map);

    boundaryLayerRef.current = L.layerGroup().addTo(map);
    wpLayerRef.current = L.layerGroup().addTo(map);
    survivorLayerRef.current = L.layerGroup().addTo(map);
    trailLineRef.current = L.polyline([], {
      color: '#38bdf8',
      weight: 2,
      opacity: 0.85,
      dashArray: '4 4',
    }).addTo(map);

    mapRef.current = map;

    const ro = new ResizeObserver(() => {
      map.invalidateSize({ animate: false });
    });
    ro.observe(containerRef.current);

    return () => {
      ro.disconnect();
      map.remove();
      mapRef.current = null;
    };
  }, []);

  // Swap base tile layer cleanly via cache-first local proxy
  useEffect(() => {
    const map = mapRef.current;
    if (!map) return;

    if (tileLayerRef.current) {
      map.removeLayer(tileLayerRef.current);
      tileLayerRef.current = null;
    }
    setTileErrors(0);

    const makeLayer = () => {
      if (baseLayer === 'offline') {
        // Offline mode overlays cached satellite tiles (offline_only=1) on top of the canvas grid!
        if (!wsOpen) return null;
        return L.tileLayer(bridgeApi.getTileUrlTemplate('satellite', true), {
          maxZoom: 22,
          maxNativeZoom: 19,
          zIndex: 1,
          attribution: 'Offline Cache',
          errorTileUrl: '',
        });
      }

      const url = wsOpen
        ? bridgeApi.getTileUrlTemplate(baseLayer, false)
        : baseLayer === 'satellite'
        ? 'https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{z}/{y}/{x}'
        : baseLayer === 'street'
        ? 'https://server.arcgisonline.com/ArcGIS/rest/services/World_Street_Map/MapServer/tile/{z}/{y}/{x}'
        : 'https://{s}.basemaps.cartocdn.com/dark_all/{z}/{x}/{y}.png';

      return L.tileLayer(url, {
        maxZoom: 22,
        maxNativeZoom: 19,
        zIndex: 1,
        attribution:
          baseLayer === 'dark'
            ? 'CartoDB Dark (cached)'
            : baseLayer === 'street'
            ? 'Esri Street (cached)'
            : 'Esri Imagery (cached)',
      });
    };

    const layer = makeLayer();
    if (layer) {
      let errCount = 0;
      layer.on('tileerror', () => {
        errCount += 1;
        setTileErrors(errCount);
      });
      layer.on('load', () => {
        setTileErrors(errCount);
      });
      layer.addTo(map);
      tileLayerRef.current = layer;
    }

    map.invalidateSize({ animate: false });
    layer?.redraw();
  }, [baseLayer, wsOpen]);

  // Compute current download bounding box
  const getTargetBounds = useCallback(() => {
    const map = mapRef.current;
    if (cacheScope === 'kml' && hasKmlBounds && kmlPreview) {
      const pts = kmlPreview.boundary.length >= 2 ? kmlPreview.boundary : kmlPreview.waypoints;
      const lats = pts.map((p) => p[0]);
      const lons = pts.map((p) => p[1]);
      return {
        ...padBoundsMeters(Math.min(...lats), Math.max(...lats), Math.min(...lons), Math.max(...lons), padM),
        region_name: kmlPreview.kml,
      };
    }
    if (map) {
      const b = map.getBounds();
      return {
        min_lat: b.getSouth(),
        max_lat: b.getNorth(),
        min_lon: b.getWest(),
        max_lon: b.getEast(),
        region_name: 'Current Map View',
      };
    }
    return null;
  }, [cacheScope, hasKmlBounds, kmlPreview, padM]);

  const refreshCacheStats = useCallback(() => {
    if (!wsOpen) return;
    bridgeApi
      .getTileCacheStats()
      .then((s) => setCacheStats(s))
      .catch(() => {});
  }, [wsOpen]);

  // Refresh stats + estimate when popover opens or params change
  useEffect(() => {
    if (!cacheOpen || !wsOpen) return;
    refreshCacheStats();
    const bounds = getTargetBounds();
    if (!bounds) return;
    setEstError(null);
    bridgeApi
      .estimateTileRegion({
        layer: 'satellite',
        min_lat: bounds.min_lat,
        max_lat: bounds.max_lat,
        min_lon: bounds.min_lon,
        max_lon: bounds.max_lon,
        min_zoom: minZoom,
        max_zoom: Math.max(minZoom, maxZoom),
      })
      .then((est) => setEstimate(est))
      .catch((err) => {
        setEstimate(null);
        setEstError(err instanceof Error ? err.message : String(err));
      });
  }, [cacheOpen, wsOpen, cacheScope, minZoom, maxZoom, padM, hasKmlBounds, kmlPreview, getTargetBounds, refreshCacheStats]);

  // Refresh cache stats when a download job finishes
  const prevJobRunningRef = useRef(false);
  useEffect(() => {
    const running = Boolean(tileJob?.running);
    if (prevJobRunningRef.current && !running) {
      refreshCacheStats();
      // If user is on offline or satellite view, reload tiles to show newly downloaded imagery immediately
      tileLayerRef.current?.redraw();
    }
    prevJobRunningRef.current = running;
  }, [tileJob?.running, refreshCacheStats]);

  const handleStartCacheDownload = async () => {
    const bounds = getTargetBounds();
    if (!bounds) return;
    setEstError(null);
    try {
      await bridgeApi.cacheTileRegion({
        layer: 'satellite',
        min_lat: bounds.min_lat,
        max_lat: bounds.max_lat,
        min_lon: bounds.min_lon,
        max_lon: bounds.max_lon,
        min_zoom: minZoom,
        max_zoom: Math.max(minZoom, maxZoom),
        region_name: bounds.region_name,
      });
      onNotify(`[Tiles] Downloading offline satellite cache for ${bounds.region_name}...`);
    } catch (err) {
      setEstError(err instanceof Error ? err.message : String(err));
    }
  };

  const handleClearSatelliteCache = async () => {
    try {
      const stats = await bridgeApi.clearTileCache('satellite');
      setCacheStats(stats);
      tileLayerRef.current?.redraw();
      onNotify('[Tiles] Cleared offline satellite cache');
    } catch (err) {
      setEstError(err instanceof Error ? err.message : String(err));
    }
  };

  // Invalidate size cleanly on expand/collapse
  useEffect(() => {
    const map = mapRef.current;
    if (!map) return;
    const t1 = window.setTimeout(() => map.invalidateSize({ animate: false }), 60);
    const t2 = window.setTimeout(() => map.invalidateSize({ animate: false }), 220);
    return () => {
      window.clearTimeout(t1);
      window.clearTimeout(t2);
    };
  }, [expanded]);

  // Escape collapses expanded map or popover
  useEffect(() => {
    if (!expanded && !cacheOpen) return;
    const onKey = (e: KeyboardEvent) => {
      if (e.key === 'Escape') {
        if (cacheOpen) setCacheOpen(false);
        else if (expanded) onToggleExpand();
      }
    };
    window.addEventListener('keydown', onKey);
    return () => window.removeEventListener('keydown', onKey);
  }, [expanded, cacheOpen, onToggleExpand]);

  // Render Scout Sweep boundary (shown when selected OR running)
  useEffect(() => {
    const layer = boundaryLayerRef.current;
    const map = mapRef.current;
    if (!layer || !map) return;
    layer.clearLayers();

    if (!isScoutSweepSelected || !kmlPreview) return;

    const pts = kmlPreview.boundary;
    if (pts.length >= 3) {
      const poly = L.polygon(pts, {
        color: '#f59e0b',
        weight: 2.2,
        opacity: 0.95,
        fillColor: '#f59e0b',
        fillOpacity: 0.08,
        dashArray: '6 5',
      });
      poly.addTo(layer);

      pts.forEach((p, idx) => {
        L.circleMarker(p, {
          radius: 3.5,
          color: '#fbbf24',
          weight: 1.5,
          fillColor: '#0f172a',
          fillOpacity: 1,
        })
          .bindTooltip(`B${idx + 1}`, { direction: 'top', className: 'sarx-wp-tip' })
          .addTo(layer);
      });

      if (hasAutoFittedKmlRef.current !== kmlPreview.kml) {
        hasAutoFittedKmlRef.current = kmlPreview.kml;
        map.fitBounds(poly.getBounds(), { padding: [26, 26], maxZoom: 20 });
      }
    } else if (kmlPreview.waypoints.length >= 2) {
      const line = L.polyline(kmlPreview.waypoints, {
        color: '#f59e0b',
        weight: 2,
        opacity: 0.7,
        dashArray: '5 6',
      }).addTo(layer);
      if (hasAutoFittedKmlRef.current !== kmlPreview.kml) {
        hasAutoFittedKmlRef.current = kmlPreview.kml;
        map.fitBounds(line.getBounds(), { padding: [30, 30], maxZoom: 20 });
      }
    }
  }, [isScoutSweepSelected, kmlPreview]);

  // Render Drone Waypoints & Sweep Path ONLY WHEN scout_sweep.py IS RUNNING
  useEffect(() => {
    const layer = wpLayerRef.current;
    if (!layer) return;
    layer.clearLayers();

    if (!isScoutSweepRunning || !kmlPreview || kmlPreview.waypoints.length === 0) return;

    const wps = kmlPreview.waypoints;
    L.polyline(wps, {
      color: '#38bdf8',
      weight: 2.6,
      opacity: 0.92,
    }).addTo(layer);

    wps.forEach((wp, idx) => {
      const isStart = idx === 0;
      const isEnd = idx === wps.length - 1;
      const icon = L.divIcon({
        className: '',
        html: `<div style="
          width:${isStart || isEnd ? 20 : 17}px;
          height:${isStart || isEnd ? 20 : 17}px;
          border-radius:9999px;
          background:${isStart ? '#10b981' : isEnd ? '#f43f5e' : '#0ea5e9'};
          border:2px solid #090d12;
          color:#ffffff;
          font-size:9px;
          font-weight:800;
          display:flex;
          align-items:center;
          justify-content:center;
          box-shadow:0 2px 6px rgba(0,0,0,0.55);
        ">${idx + 1}</div>`,
        iconSize: [isStart || isEnd ? 20 : 17, isStart || isEnd ? 20 : 17],
        iconAnchor: [isStart || isEnd ? 10 : 8.5, isStart || isEnd ? 10 : 8.5],
      });
      L.marker(wp, { icon })
        .bindPopup(
          `<div style="font-size:11px"><b>WP ${idx + 1}${isStart ? ' (Start)' : isEnd ? ' (End)' : ''}</b><br/>` +
            `<span style="font-family:monospace;color:#94a3b8">${wp[0].toFixed(7)}, ${wp[1].toFixed(7)}</span></div>`
        )
        .addTo(layer);
    });
  }, [isScoutSweepRunning, kmlPreview]);

  // Render Geotagged Survivors
  useEffect(() => {
    const layer = survivorLayerRef.current;
    if (!layer) return;
    layer.clearLayers();

    survivors.forEach((s) => {
      const bg = s.status === 'Uploaded' ? '#10b981' : s.send ? '#f43f5e' : '#64748b';
      const icon = L.divIcon({
        className: '',
        html: `<div style="
          position:relative;
          min-width:24px;
          height:20px;
          padding:0 5px;
          border-radius:9999px;
          background:${bg};
          border:2px solid #fff;
          color:#fff;
          font-size:9px;
          font-weight:800;
          display:flex;
          align-items:center;
          justify-content:center;
          box-shadow:0 2px 8px rgba(0,0,0,0.65);
          white-space:nowrap;
        ">S${s.id}</div>`,
        iconSize: [28, 20],
        iconAnchor: [14, 10],
      });

      const popupEl = document.createElement('div');
      popupEl.style.fontSize = '11px';
      popupEl.style.minWidth = '165px';
      popupEl.innerHTML = `
        <div style="display:flex;justify-content:space-between;align-items:center;margin-bottom:4px">
          <b style="color:${bg}">Survivor #${String(s.id).padStart(2, '0')}</b>
          <span style="font-size:10px;color:#94a3b8">${s.status}</span>
        </div>
        <div style="font-family:monospace;font-size:10px;color:#cbd5e1;margin-bottom:3px">
          ${s.lat.toFixed(7)}, ${s.lon.toFixed(7)}
        </div>
        <div style="font-size:10px;color:#94a3b8;margin-bottom:6px">
          Conf: <b>${s.conf.toFixed(2)}</b> · ${s.time} · Send: <b>${s.send ? 'Yes' : 'Skip'}</b>
        </div>
        <div style="display:flex;gap:6px">
          <button data-act="toggle" style="flex:1;padding:3px 6px;border-radius:4px;border:1px solid #38bdf8;background:rgba(56,189,248,0.16);color:#e0f2fe;font-size:10px;cursor:pointer">
            ${s.send ? 'Skip' : 'Mark Send'}
          </button>
          <button data-act="remove" style="padding:3px 6px;border-radius:4px;border:1px solid #f43f5e;background:rgba(244,63,94,0.16);color:#ffe4e6;font-size:10px;cursor:pointer">
            Remove
          </button>
        </div>
      `;
      popupEl.querySelector('[data-act="toggle"]')?.addEventListener('click', () => {
        onToggleSurvivorSend(s.id);
      });
      popupEl.querySelector('[data-act="remove"]')?.addEventListener('click', () => {
        onRemoveSurvivor(s.id);
      });

      L.marker([s.lat, s.lon], { icon, zIndexOffset: 500 })
        .bindPopup(popupEl)
        .addTo(layer);
    });
  }, [survivors, onToggleSurvivorSend, onRemoveSurvivor]);

  // Pan to focused survivor from table
  useEffect(() => {
    if (focusSurvivorId === null || !mapRef.current) return;
    const target = survivors.find((s) => s.id === focusSurvivorId);
    if (target) {
      mapRef.current.panTo([target.lat, target.lon], { animate: true });
    }
  }, [focusSurvivorId, survivors]);

  // Update Home marker
  useEffect(() => {
    const map = mapRef.current;
    if (!map) return;
    if (tlm.home_lat != null && tlm.home_lon != null) {
      if (!homeMarkerRef.current) {
        const icon = L.divIcon({
          className: '',
          html: `<div style="width:18px;height:18px;border-radius:4px;background:#facc15;border:2px solid #090d12;color:#090d12;font-size:10px;font-weight:900;display:flex;align-items:center;justify-content:center;box-shadow:0 2px 6px rgba(0,0,0,0.6)">H</div>`,
          iconSize: [18, 18],
          iconAnchor: [9, 9],
        });
        homeMarkerRef.current = L.marker([tlm.home_lat, tlm.home_lon], { icon })
          .bindTooltip('Home / Launch', { direction: 'top' })
          .addTo(map);
      } else {
        homeMarkerRef.current.setLatLng([tlm.home_lat, tlm.home_lon]);
      }
    } else if (homeMarkerRef.current) {
      map.removeLayer(homeMarkerRef.current);
      homeMarkerRef.current = null;
    }
  }, [tlm.home_lat, tlm.home_lon]);

  // Update Flight Trail
  useEffect(() => {
    trailLineRef.current?.setLatLngs(trail);
  }, [trail]);

  // Update Drone position & rotated heading arrow
  useEffect(() => {
    const map = mapRef.current;
    if (!map) return;
    if (tlm.lat == null || tlm.lon == null) return;

    const hdg = Number.isFinite(tlm.yaw ?? NaN) ? (tlm.yaw as number) : 0;
    const icon = L.divIcon({
      className: '',
      html: `<div style="transform:rotate(${hdg}deg);width:30px;height:30px;display:flex;align-items:center;justify-content:center;filter:drop-shadow(0 2px 6px rgba(0,0,0,0.8))">
        <svg viewBox="0 0 32 32" width="28" height="28">
          <path d="M16 3 L26 27 L16 21 L6 27 Z" fill="${tlm.armed ? '#ef4444' : '#38bdf8'}" stroke="#ffffff" stroke-width="2" stroke-linejoin="round"/>
        </svg>
      </div>`,
      iconSize: [30, 30],
      iconAnchor: [15, 15],
    });

    if (!droneMarkerRef.current) {
      droneMarkerRef.current = L.marker([tlm.lat, tlm.lon], { icon, zIndexOffset: 900 }).addTo(map);
    } else {
      droneMarkerRef.current.setLatLng([tlm.lat, tlm.lon]);
      droneMarkerRef.current.setIcon(icon);
    }

    if (followDrone) {
      map.panTo([tlm.lat, tlm.lon], { animate: false });
    }
  }, [tlm.lat, tlm.lon, tlm.yaw, tlm.armed, followDrone]);

  const handleFitAll = () => {
    const map = mapRef.current;
    if (!map) return;
    const pts: [number, number][] = [];
    if (isScoutSweepSelected && kmlPreview) {
      pts.push(...kmlPreview.boundary);
      if (isScoutSweepRunning) pts.push(...kmlPreview.waypoints);
    }
    survivors.forEach((s) => pts.push([s.lat, s.lon]));
    if (tlm.lat != null && tlm.lon != null) pts.push([tlm.lat, tlm.lon]);
    if (tlm.home_lat != null && tlm.home_lon != null) pts.push([tlm.home_lat, tlm.home_lon]);
    if (pts.length >= 2) {
      map.fitBounds(L.latLngBounds(pts), { padding: [30, 30], maxZoom: 20 });
    } else if (pts.length === 1) {
      map.setView(pts[0], 19);
    }
  };

  const mapCardClass = expanded
    ? 'fixed inset-3 z-[1500] bg-[#0b1017] border border-sky-500/50 rounded-xl shadow-[0_0_60px_rgba(0,0,0,0.85)] flex flex-col overflow-hidden'
    : 'relative bg-[#0e141c] border border-slate-800/90 rounded-lg flex flex-col overflow-hidden h-full min-h-0';

  const hasDroneFix = tlm.lat != null && tlm.lon != null;
  const battLow = tlm.battery_pct != null && tlm.battery_pct <= 25;
  const pctDone = tileJob && tileJob.total > 0 ? Math.round((tileJob.done / tileJob.total) * 100) : 0;

  return (
    <>
      {expanded && (
        <div
          className="fixed inset-0 z-[1490] bg-black/65 backdrop-blur-[2px]"
          onClick={onToggleExpand}
        />
      )}
      <div className={mapCardClass}>
        {/* Map Header */}
        <div className="h-8 px-2 bg-[#0b1118] border-b border-slate-800/90 flex items-center justify-between gap-1.5 shrink-0">
          <div className="flex items-center gap-1.5 min-w-0">
            {/* Segmented one-click layer switcher */}
            <div className="flex items-center bg-[#141c26] border border-slate-700/80 rounded overflow-hidden shrink-0">
              {(
                [
                  ['satellite', 'Sat'],
                  ['dark', 'Dark'],
                  ['street', 'Map'],
                  ['offline', 'Off'],
                ] as [BaseLayerId, string][]
              ).map(([id, label]) => (
                <button
                  key={id}
                  onClick={() => setBaseLayer(id)}
                  title={
                    id === 'offline'
                      ? 'Offline mode: shows cached satellite tiles over tactical grid'
                      : `Switch base layer to ${label}`
                  }
                  className={`h-6 px-1.5 text-[9.5px] font-bold transition cursor-pointer ${
                    baseLayer === id
                      ? 'bg-sky-500/25 text-sky-200'
                      : 'text-slate-400 hover:text-slate-100'
                  }`}
                >
                  {label}
                </button>
              ))}
            </div>

            {isScoutSweepSelected && kmlPreview && (
              <span
                className={`hidden sm:inline-flex px-1.5 py-0.5 rounded text-[9px] font-semibold border truncate ${
                  isScoutSweepRunning
                    ? 'bg-sky-500/15 text-sky-300 border-sky-400/45'
                    : 'bg-amber-500/15 text-amber-300 border-amber-400/40'
                }`}
              >
                {isScoutSweepRunning
                  ? `SWEEP · ${kmlPreview.waypoints.length} WP`
                  : `${kmlPreview.area_m2 > 0 ? `${Math.round(kmlPreview.area_m2)}m²` : kmlPreview.kml}`}
              </span>
            )}
            {kmlLoading && <span className="text-[9px] text-slate-400">loading...</span>}
          </div>

          <div className="flex items-center gap-1 shrink-0">
            <button
              onClick={() => {
                setCacheOpen((v) => !v);
                if (!hasKmlBounds) setCacheScope('view');
              }}
              disabled={!wsOpen}
              title="Download satellite tiles of this region for offline use"
              className={`h-6 px-1.5 rounded border text-[9.5px] font-semibold inline-flex items-center gap-1 cursor-pointer disabled:opacity-35 ${
                cacheOpen || tileJob?.running
                  ? 'bg-emerald-500/20 border-emerald-400/60 text-emerald-200'
                  : 'bg-[#141c26] border-slate-700/80 text-slate-300 hover:border-emerald-500/60 hover:text-emerald-200'
              }`}
            >
              <CloudDownload className="w-3 h-3" />
              {tileJob?.running ? `${pctDone}%` : 'Cache'}
            </button>

            <button
              onClick={() => setFollowDrone((v) => !v)}
              title="Follow drone position"
              className={`h-6 w-6 rounded border flex items-center justify-center cursor-pointer ${
                followDrone
                  ? 'bg-sky-500/20 border-sky-400/60 text-sky-300'
                  : 'bg-[#141c26] border-slate-700/80 text-slate-400 hover:text-slate-100'
              }`}
            >
              <LocateFixed className="w-3 h-3" />
            </button>
            <button
              onClick={handleFitAll}
              title="Fit boundary, waypoints, survivors & drone"
              className="h-6 w-6 rounded bg-[#141c26] border border-slate-700/80 text-slate-300 hover:border-sky-500/60 hover:text-sky-200 flex items-center justify-center cursor-pointer"
            >
              <Crosshair className="w-3 h-3" />
            </button>
            {trail.length > 0 && (
              <button
                onClick={onClearTrail}
                title="Clear flight trail"
                className="h-6 w-6 rounded bg-[#141c26] border border-slate-700/80 text-slate-400 hover:text-rose-300 flex items-center justify-center cursor-pointer"
              >
                <Trash2 className="w-3 h-3" />
              </button>
            )}
            <button
              onClick={onToggleExpand}
              title={expanded ? 'Collapse map (Esc)' : 'Expand map'}
              className="h-6 w-6 rounded bg-sky-500/15 border border-sky-400/45 text-sky-200 hover:bg-sky-500/25 flex items-center justify-center cursor-pointer"
            >
              {expanded ? <Minimize2 className="w-3 h-3" /> : <Maximize2 className="w-3 h-3" />}
            </button>
          </div>
        </div>

        {/* Map canvas + overlays */}
        <div className="relative flex-1 min-h-0">
          <div ref={containerRef} className="w-full h-full" />

          {/* Offline Satellite Cache Popover */}
          {cacheOpen && (
            <div className="absolute top-2 left-2 z-[700] w-[268px] bg-[#0c121a]/95 backdrop-blur-md border border-slate-700/90 rounded-lg shadow-2xl p-2.5 text-[10.5px] flex flex-col gap-2">
              <div className="flex items-center justify-between">
                <div className="flex items-center gap-1.5 font-bold text-slate-100">
                  <HardDrive className="w-3.5 h-3.5 text-emerald-400" />
                  Offline Satellite Cache
                </div>
                <button
                  onClick={() => setCacheOpen(false)}
                  className="text-slate-400 hover:text-slate-100 cursor-pointer"
                >
                  <X className="w-3.5 h-3.5" />
                </button>
              </div>

              <p className="text-[9.5px] text-slate-400 leading-snug">
                Download Esri satellite tiles for this area once, then switch to <b>Off</b> in the field to view real satellite imagery with no internet.
              </p>

              {/* Scope */}
              <div className="grid grid-cols-2 gap-1">
                <button
                  onClick={() => setCacheScope('kml')}
                  disabled={!hasKmlBounds}
                  className={`h-6 rounded border text-[10px] font-semibold cursor-pointer disabled:opacity-35 ${
                    cacheScope === 'kml'
                      ? 'bg-sky-500/20 border-sky-400/60 text-sky-200'
                      : 'bg-[#141c26] border-slate-700 text-slate-400'
                  }`}
                >
                  KML Area
                </button>
                <button
                  onClick={() => setCacheScope('view')}
                  className={`h-6 rounded border text-[10px] font-semibold cursor-pointer ${
                    cacheScope === 'view'
                      ? 'bg-sky-500/20 border-sky-400/60 text-sky-200'
                      : 'bg-[#141c26] border-slate-700 text-slate-400'
                  }`}
                >
                  Current View
                </button>
              </div>

              {/* Zoom + padding controls */}
              <div className="flex items-center gap-1.5 text-[10px]">
                <label className="flex items-center gap-1 text-slate-400">
                  Z
                  <select
                    value={minZoom}
                    onChange={(e) => setMinZoom(Number(e.target.value))}
                    className="h-6 bg-[#141c26] border border-slate-700 rounded px-1 text-slate-100"
                  >
                    {[13, 14, 15, 16, 17].map((z) => (
                      <option key={z} value={z}>
                        {z}
                      </option>
                    ))}
                  </select>
                </label>
                <span className="text-slate-500">→</span>
                <select
                  value={maxZoom}
                  onChange={(e) => setMaxZoom(Number(e.target.value))}
                  className="h-6 bg-[#141c26] border border-slate-700 rounded px-1 text-slate-100"
                >
                  {[16, 17, 18, 19].map((z) => (
                    <option key={z} value={z}>
                      {z}
                    </option>
                  ))}
                </select>
                {cacheScope === 'kml' && (
                  <label className="ml-auto flex items-center gap-1 text-slate-400">
                    Pad
                    <input
                      type="number"
                      min={20}
                      max={1000}
                      step={20}
                      value={padM}
                      onChange={(e) => setPadM(Math.max(20, Math.min(1000, Number(e.target.value) || 100)))}
                      className="h-6 w-12 bg-[#141c26] border border-slate-700 rounded px-1 font-mono text-slate-100"
                    />
                    m
                  </label>
                )}
              </div>

              {/* Estimate */}
              {estimate && (
                <div className="bg-[#090e14] border border-slate-800 rounded px-2 py-1 font-mono text-[9.5px] text-slate-300 flex items-center justify-between">
                  <span>
                    {estimate.to_download} new / {estimate.total_tiles} total
                  </span>
                  <span className={estimate.capped ? 'text-rose-300' : 'text-emerald-300'}>
                    ~{estimate.est_mb} MB
                  </span>
                </div>
              )}

              {estError && (
                <div className="text-[9.5px] text-rose-300 bg-rose-950/60 border border-rose-500/40 rounded px-2 py-1">
                  {estError}
                </div>
              )}

              {/* Active progress bar */}
              {tileJob?.running && (
                <div className="flex flex-col gap-1">
                  <div className="h-1.5 w-full bg-slate-800 rounded-full overflow-hidden">
                    <div
                      className="h-full bg-emerald-400 transition-all"
                      style={{ width: `${pctDone}%` }}
                    />
                  </div>
                  <div className="flex items-center justify-between text-[9.5px] font-mono text-slate-300">
                    <span>
                      {tileJob.done}/{tileJob.total} ({pctDone}%)
                    </span>
                    <button
                      onClick={() => bridgeApi.cancelTileCache().catch(() => {})}
                      className="text-rose-300 hover:underline cursor-pointer"
                    >
                      Cancel
                    </button>
                  </div>
                </div>
              )}

              {/* Actions */}
              <div className="flex items-center gap-1.5">
                <button
                  onClick={handleStartCacheDownload}
                  disabled={Boolean(tileJob?.running) || Boolean(estimate?.capped)}
                  className="flex-1 h-7 rounded bg-emerald-500/20 border border-emerald-500/50 text-emerald-200 hover:bg-emerald-500/30 font-semibold text-[10.5px] inline-flex items-center justify-center gap-1 disabled:opacity-35 cursor-pointer"
                >
                  <CloudDownload className="w-3 h-3" />
                  Save Offline
                </button>
                <button
                  onClick={handleClearSatelliteCache}
                  disabled={Boolean(tileJob?.running)}
                  title="Delete cached satellite tiles"
                  className="h-7 px-2 rounded bg-[#141c26] border border-slate-700 text-slate-400 hover:text-rose-300 text-[10px] disabled:opacity-35 cursor-pointer"
                >
                  Clear
                </button>
              </div>

              {cacheStats && (
                <div className="text-[9.5px] font-mono text-slate-400 border-t border-slate-800/80 pt-1 flex items-center justify-between">
                  <span>Saved (Sat): {cacheStats.layers.satellite?.count ?? 0} tiles</span>
                  <span>{cacheStats.layers.satellite?.size_mb ?? 0} MB</span>
                </div>
              )}
            </div>
          )}

          {/* Top-right Flight Mode / GPS / Battery pill */}
          <div className="pointer-events-none absolute top-2 right-2 z-[600] flex flex-col items-end gap-1">
            <div className="flex items-center gap-1.5 bg-[#0a0f16]/82 backdrop-blur-sm border border-slate-700/70 rounded-md px-2 py-1 text-[10px] font-semibold">
              <span
                className={`inline-flex items-center gap-1 ${
                  tlm.armed ? 'text-rose-300' : 'text-emerald-300'
                }`}
              >
                {tlm.armed ? <ShieldAlert className="w-3 h-3" /> : <ShieldCheck className="w-3 h-3" />}
                {tlm.armed == null ? 'DISARM' : tlm.armed ? 'ARMED' : 'SAFE'}
              </span>
              <span className="text-slate-600">|</span>
              <span className="text-sky-300 font-mono">{tlm.mode || '--'}</span>
            </div>

            <div className="flex items-center gap-2 bg-[#0a0f16]/80 backdrop-blur-sm border border-slate-700/70 rounded-md px-2 py-0.5 text-[9.5px] font-mono tabular-nums text-slate-200">
              <span className="inline-flex items-center gap-1">
                <Satellite className="w-2.5 h-2.5 text-sky-400" />
                {tlm.fix_name || '--'} {tlm.satellites != null ? `(${tlm.satellites})` : ''}
                {tlm.hdop != null ? ` · ${tlm.hdop.toFixed(1)}` : ''}
              </span>
              <span className={`inline-flex items-center gap-1 ${battLow ? 'text-rose-300' : 'text-emerald-300'}`}>
                <BatteryCharging className="w-2.5 h-2.5" />
                {tlm.battery_pct != null ? `${tlm.battery_pct}%` : '--'}
                {tlm.battery_v != null ? ` ${fmtNum(tlm.battery_v, 1)}V` : ''}
              </span>
            </div>

            {baseLayer === 'offline' && (
              <div className="bg-sky-950/85 border border-sky-500/45 text-sky-200 rounded px-2 py-0.5 text-[9px]">
                Offline mode · Cached Sat + Grid
              </div>
            )}
            {tileErrors > 0 && baseLayer !== 'offline' && (
              <div className="bg-amber-950/85 border border-amber-500/45 text-amber-200 rounded px-2 py-0.5 text-[9px]">
                {tileErrors} tile(s) uncached/unreachable
              </div>
            )}
            {isScoutSweepSelected && !isScoutSweepRunning && kmlPreview && (
              <div className="bg-amber-950/85 border border-amber-500/45 text-amber-200 rounded px-2 py-0.5 text-[9.5px]">
                Boundary shown · WPs show when running
              </div>
            )}
            {kmlError && (
              <div className="bg-rose-950/85 border border-rose-500/50 text-rose-200 rounded px-2 py-0.5 text-[9.5px] max-w-[220px] truncate">
                {kmlError}
              </div>
            )}
            {!hasDroneFix && (
              <div className="bg-slate-900/80 border border-slate-700/80 text-slate-400 rounded px-2 py-0.5 text-[9.5px]">
                No GPS fix yet
              </div>
            )}
          </div>

          {/* Bottom-left Artificial Horizon + Critical Telemetry HUD */}
          <div className="absolute bottom-2 left-2 z-[600]">
            <AttitudeHud tlm={tlm} expanded={expanded} />
          </div>

          {/* Expanded map bottom-right legend */}
          {expanded && (
            <div className="pointer-events-none absolute bottom-6 right-2 z-[600] bg-[#0a0f16]/85 backdrop-blur-sm border border-slate-700/70 rounded-lg px-3 py-2 text-[10.5px] flex flex-col gap-1">
              <div className="flex items-center gap-3 text-slate-300">
                <span className="inline-flex items-center gap-1.5">
                  <span className="w-3 h-0.5 bg-amber-400 inline-block" /> Boundary
                </span>
                <span className="inline-flex items-center gap-1.5">
                  <span className="w-3 h-0.5 bg-sky-400 inline-block" /> Sweep WPs (while running)
                </span>
                <span className="inline-flex items-center gap-1.5">
                  <span className="w-2.5 h-2.5 rounded-full bg-rose-500 inline-block" /> Survivor ({survivors.length})
                </span>
              </div>
              {kmlPreview && isScoutSweepSelected && (
                <div className="text-[10px] font-mono text-slate-400">
                  {kmlPreview.kml} · {kmlPreview.strip_count} strips · spacing {kmlPreview.spacing_m}m · dist {kmlPreview.total_distance_m}m · {kmlPreview.all_waypoints_inside ? 'ALL INSIDE' : 'CHECK EDGE'}
                </div>
              )}
              {hasDroneFix && (
                <div className="text-[10px] font-mono text-sky-200/90">
                  POS {tlm.lat!.toFixed(7)}, {tlm.lon!.toFixed(7)}
                </div>
              )}
            </div>
          )}
        </div>
      </div>
    </>
  );
}
