import { Radio, RefreshCw, Unplug, Plug, FlaskConical, Wifi, WifiOff } from 'lucide-react';
import type { IOStats, PortInfo } from '../types';
import { formatBytes } from '../utils/format';

interface HeaderBarProps {
  wsOpen: boolean;
  connected: boolean;
  demoMode: boolean;
  ports: PortInfo[];
  port: string;
  baud: string;
  mpPort: string;
  udpMode: 'udp_push' | 'udp_host';
  fcOnline: boolean;
  piOnline: boolean;
  stats: IOStats;
  connecting: boolean;
  onPortChange: (v: string) => void;
  onBaudChange: (v: string) => void;
  onMpPortChange: (v: string) => void;
  onUdpModeChange: (v: 'udp_push' | 'udp_host') => void;
  onRefreshPorts: () => void;
  onToggleConnect: () => void;
  onToggleDemo: () => void;
}

export function HeaderBar({
  wsOpen,
  connected,
  demoMode,
  ports,
  port,
  baud,
  mpPort,
  udpMode,
  fcOnline,
  piOnline,
  stats,
  connecting,
  onPortChange,
  onBaudChange,
  onMpPortChange,
  onUdpModeChange,
  onRefreshPorts,
  onToggleConnect,
  onToggleDemo,
}: HeaderBarProps) {
  return (
    <header className="h-11 shrink-0 bg-[#0d1218] border-b border-slate-800/90 px-3 flex items-center justify-between gap-2 overflow-hidden">
      {/* Brand + Bridge WS status */}
      <div className="flex items-center gap-2.5 shrink-0">
        <div className="flex items-center gap-1.5">
          <div className="h-6 w-6 rounded-md bg-sky-500/15 border border-sky-400/35 flex items-center justify-center">
            <Radio className="w-3.5 h-3.5 text-sky-400" />
          </div>
          <div className="leading-tight">
            <div className="text-[12px] font-bold tracking-wide text-slate-100">SARX GCS</div>
          </div>
        </div>
        <span
          title={wsOpen ? 'Local Python bridge connected' : 'Local Python bridge offline (start bridge_server.py)'}
          className={`inline-flex items-center gap-1 px-1.5 py-0.5 rounded text-[10px] font-semibold border ${
            wsOpen
              ? 'bg-emerald-500/10 text-emerald-300 border-emerald-500/30'
              : 'bg-rose-500/10 text-rose-300 border-rose-500/30'
          }`}
        >
          {wsOpen ? <Wifi className="w-2.5 h-2.5" /> : <WifiOff className="w-2.5 h-2.5" />}
          {wsOpen ? 'BRIDGE' : 'NO BRIDGE'}
        </span>
      </div>

      {/* ESP32 DroneBridge Connection Controls */}
      <div className="flex items-center gap-1.5 min-w-0">
        <label className="text-[10px] text-slate-400 uppercase tracking-wider shrink-0">COM</label>
        <select
          value={port}
          onChange={(e) => onPortChange(e.target.value)}
          disabled={connected}
          className="h-7 bg-[#141b24] border border-slate-700/80 rounded px-1.5 text-[11px] text-slate-100 outline-none focus:border-sky-500 disabled:opacity-50 max-w-[130px]"
        >
          {ports.length === 0 ? (
            <option value="">No ports</option>
          ) : (
            ports.map((p) => (
              <option key={p.device} value={p.device}>
                {p.device}
              </option>
            ))
          )}
        </select>
        <button
          onClick={onRefreshPorts}
          disabled={connected}
          title="Refresh COM ports"
          className="h-7 w-7 flex items-center justify-center rounded bg-[#141b24] border border-slate-700/80 text-slate-300 hover:text-sky-300 hover:border-sky-500/60 disabled:opacity-40 cursor-pointer"
        >
          <RefreshCw className="w-3 h-3" />
        </button>

        <label className="text-[10px] text-slate-400 uppercase tracking-wider ml-1 shrink-0">Baud</label>
        <input
          value={baud}
          onChange={(e) => onBaudChange(e.target.value)}
          disabled={connected}
          className="h-7 w-[62px] bg-[#141b24] border border-slate-700/80 rounded px-1.5 text-[11px] tabular-nums text-slate-100 outline-none focus:border-sky-500 disabled:opacity-50"
        />

        <label className="text-[10px] text-slate-400 uppercase tracking-wider ml-1 shrink-0">MP</label>
        <input
          value={mpPort}
          onChange={(e) => onMpPortChange(e.target.value)}
          disabled={connected}
          className="h-7 w-[54px] bg-[#141b24] border border-slate-700/80 rounded px-1.5 text-[11px] tabular-nums text-slate-100 outline-none focus:border-sky-500 disabled:opacity-50"
        />
        <select
          value={udpMode}
          onChange={(e) => onUdpModeChange(e.target.value as 'udp_push' | 'udp_host')}
          disabled={connected}
          className="h-7 bg-[#141b24] border border-slate-700/80 rounded px-1.5 text-[11px] text-slate-100 outline-none focus:border-sky-500 disabled:opacity-50"
        >
          <option value="udp_push">UDP (MP listens)</option>
          <option value="udp_host">UDPCI (Host)</option>
        </select>

        <button
          onClick={onToggleConnect}
          disabled={connecting || (!wsOpen && !connected)}
          className={`h-7 px-2.5 rounded text-[11px] font-semibold inline-flex items-center gap-1 transition cursor-pointer disabled:opacity-40 ${
            connected
              ? 'bg-rose-500/20 text-rose-200 border border-rose-500/50 hover:bg-rose-500/30'
              : 'bg-sky-500/20 text-sky-200 border border-sky-400/50 hover:bg-sky-500/30'
          }`}
        >
          {connected ? <Unplug className="w-3 h-3" /> : <Plug className="w-3 h-3" />}
          {connecting ? '...' : connected ? 'Disconnect' : 'Connect'}
        </button>
      </div>

      {/* Link Status + IO + Demo toggle */}
      <div className="flex items-center gap-1.5 shrink-0">
        <span
          className={`inline-flex items-center gap-1 px-2 py-0.5 rounded-full text-[10px] font-semibold border ${
            fcOnline
              ? 'bg-emerald-500/15 text-emerald-300 border-emerald-500/40'
              : connected
              ? 'bg-amber-500/15 text-amber-300 border-amber-500/40'
              : 'bg-slate-800/70 text-slate-400 border-slate-700'
          }`}
        >
          <span
            className={`w-1.5 h-1.5 rounded-full ${
              fcOnline ? 'bg-emerald-400' : connected ? 'bg-amber-400 animate-pulse' : 'bg-slate-500'
            }`}
          />
          Pixhawk
        </span>

        <span
          className={`inline-flex items-center gap-1 px-2 py-0.5 rounded-full text-[10px] font-semibold border ${
            piOnline
              ? 'bg-emerald-500/15 text-emerald-300 border-emerald-500/40'
              : connected
              ? 'bg-rose-500/15 text-rose-300 border-rose-500/40'
              : 'bg-slate-800/70 text-slate-400 border-slate-700'
          }`}
        >
          <span
            className={`w-1.5 h-1.5 rounded-full ${
              piOnline ? 'bg-emerald-400' : connected ? 'bg-rose-400' : 'bg-slate-500'
            }`}
          />
          Pi 192
        </span>

        <span className="hidden 2xl:inline text-[10px] text-slate-400 tabular-nums ml-1">
          UDP {formatBytes(stats.udp_rx)}/{formatBytes(stats.udp_tx)}
        </span>

        <button
          onClick={onToggleDemo}
          disabled={connected}
          title="Toggle offline demo simulation (telemetry, sweep & survivor pins)"
          className={`h-7 px-2 rounded text-[10px] font-semibold inline-flex items-center gap-1 border transition cursor-pointer disabled:opacity-35 ${
            demoMode
              ? 'bg-amber-500/20 text-amber-200 border-amber-400/60'
              : 'bg-[#141b24] text-slate-300 border-slate-700/80 hover:border-amber-500/50 hover:text-amber-200'
          }`}
        >
          <FlaskConical className="w-3 h-3" />
          {demoMode ? 'DEMO ON' : 'Demo'}
        </button>
      </div>
    </header>
  );
}
