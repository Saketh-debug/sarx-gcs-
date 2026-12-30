import { useState } from 'react';
import {
  Video,
  VideoOff,
  Search,
  Camera,
  Maximize2,
  Minimize2,
} from 'lucide-react';
import type { VideoConfig, VideoStatus } from '../types';
import { bridgeApi } from '../services/bridgeApi';
import { parseVideoRes } from '../utils/format';

interface VideoPanelProps {
  config: VideoConfig;
  status: VideoStatus;
  sources: string[];
  onScan: (backend: string) => void;
  onStart: (params: { source: string; backend: string; width: number; height: number; hud: boolean }) => void;
  onStop: () => void;
  onToggleHud: (hud: boolean) => void;
  onSnapshot: () => void;
}

export function VideoPanel({
  config,
  status,
  sources,
  onScan,
  onStart,
  onStop,
  onToggleHud,
  onSnapshot,
}: VideoPanelProps) {
  const [source, setSource] = useState(config.default_source);
  const [backend, setBackend] = useState(config.default_backend);
  const [resLabel, setResLabel] = useState('Auto');
  const [hud, setHud] = useState(true);
  const [expanded, setExpanded] = useState(false);
  const [streamNonce, setStreamNonce] = useState(1);

  const backendCode = backend.startsWith('DirectShow') ? 'dshow' : 'auto';
  const sourceList = Array.from(new Set([source, ...sources, '0', '1', '2'])).filter(Boolean);

  const handleStart = () => {
    const [width, height] = parseVideoRes(resLabel);
    setStreamNonce((n) => n + 1);
    onStart({ source, backend: backendCode, width, height, hud });
  };

  const levelClass =
    status.level === 'ok'
      ? 'text-emerald-300'
      : status.level === 'warn'
      ? 'text-amber-300'
      : status.level === 'error'
      ? 'text-rose-300'
      : 'text-slate-400';

  const cardClass = expanded
    ? 'fixed inset-6 z-[1500] bg-[#0b1017] border border-sky-500/50 rounded-xl shadow-2xl flex flex-col overflow-hidden'
    : 'bg-[#0e141c] border border-slate-800/90 rounded-lg flex flex-col overflow-hidden h-full min-h-0';

  return (
    <>
      {expanded && (
        <div
          className="fixed inset-0 z-[1490] bg-black/70 backdrop-blur-[2px]"
          onClick={() => setExpanded(false)}
        />
      )}
      <div className={cardClass}>
        {/* Header */}
        <div className="px-2.5 py-1.5 bg-[#0b1118] border-b border-slate-800/90 flex items-center justify-between gap-2 shrink-0">
          <div className="flex items-center gap-1.5 min-w-0">
            <Video className="w-3 h-3 text-sky-400 shrink-0" />
            <span className="text-[10.5px] font-bold uppercase tracking-wider text-slate-200 truncate">
              FPV Video
            </span>
            <span className={`text-[9.5px] font-mono truncate ${levelClass}`} title={status.text}>
              {status.text}
            </span>
          </div>
          <div className="flex items-center gap-1 shrink-0">
            <button
              onClick={onSnapshot}
              disabled={!status.running}
              title="Save snapshot PNG"
              className="h-5 px-1.5 rounded bg-[#141c26] border border-slate-700/80 text-slate-300 hover:text-sky-200 disabled:opacity-35 inline-flex items-center gap-1 text-[9.5px] cursor-pointer"
            >
              <Camera className="w-2.5 h-2.5" />
            </button>
            <button
              onClick={() => setExpanded((v) => !v)}
              title={expanded ? 'Dock video' : 'Expand video'}
              className="h-5 w-5 rounded bg-[#141c26] border border-slate-700/80 text-slate-300 hover:text-sky-200 flex items-center justify-center cursor-pointer"
            >
              {expanded ? <Minimize2 className="w-2.5 h-2.5" /> : <Maximize2 className="w-2.5 h-2.5" />}
            </button>
          </div>
        </div>

        {/* Controls */}
        <div className="px-2 py-1.5 border-b border-slate-800/70 flex flex-wrap items-center gap-1 text-[10px] shrink-0">
          <select
            value={source}
            onChange={(e) => setSource(e.target.value)}
            className="h-6 bg-[#151d27] border border-slate-700/80 rounded px-1 text-[10px] text-slate-100 outline-none focus:border-sky-500 max-w-[95px]"
          >
            {sourceList.map((s) => (
              <option key={s} value={s}>
                {s}
              </option>
            ))}
          </select>
          <button
            onClick={() => onScan(backendCode)}
            disabled={!config.available}
            title="Scan USB cameras"
            className="h-6 px-1.5 rounded bg-[#151d27] border border-slate-700/80 text-slate-300 hover:text-sky-200 disabled:opacity-35 inline-flex items-center gap-1 cursor-pointer"
          >
            <Search className="w-2.5 h-2.5" />
          </button>

          <select
            value={backend}
            onChange={(e) => setBackend(e.target.value)}
            className="h-6 bg-[#151d27] border border-slate-700/80 rounded px-1 text-[10px] text-slate-100 outline-none focus:border-sky-500 max-w-[92px]"
          >
            {config.backends.map((b) => (
              <option key={b} value={b}>
                {b}
              </option>
            ))}
          </select>

          <select
            value={resLabel}
            onChange={(e) => setResLabel(e.target.value)}
            className="h-6 bg-[#151d27] border border-slate-700/80 rounded px-1 text-[10px] text-slate-100 outline-none focus:border-sky-500 max-w-[82px]"
          >
            {config.resolutions.map((r) => (
              <option key={r} value={r}>
                {r}
              </option>
            ))}
          </select>

          <label className="inline-flex items-center gap-1 text-slate-300 ml-0.5 cursor-pointer">
            <input
              type="checkbox"
              checked={hud}
              onChange={(e) => {
                setHud(e.target.checked);
                onToggleHud(e.target.checked);
              }}
              className="accent-sky-400"
            />
            HUD
          </label>

          {status.running ? (
            <button
              onClick={onStop}
              className="ml-auto h-6 px-2 rounded bg-rose-500/20 border border-rose-500/45 text-rose-200 hover:bg-rose-500/30 font-semibold inline-flex items-center gap-1 cursor-pointer"
            >
              <VideoOff className="w-2.5 h-2.5" />
              Stop
            </button>
          ) : (
            <button
              onClick={handleStart}
              disabled={!config.available}
              className="ml-auto h-6 px-2 rounded bg-sky-500/20 border border-sky-400/50 text-sky-200 hover:bg-sky-500/30 font-semibold disabled:opacity-35 inline-flex items-center gap-1 cursor-pointer"
            >
              <Video className="w-2.5 h-2.5" />
              Start
            </button>
          )}
        </div>

        {/* Video stage */}
        <div className="flex-1 min-h-0 bg-[#06090d] flex items-center justify-center overflow-hidden relative">
          {status.running ? (
            <img
              src={bridgeApi.getVideoStreamUrl(streamNonce)}
              alt="Live FPV Stream"
              className="w-full h-full object-contain"
            />
          ) : (
            <div className="text-center px-4 text-[10.5px] text-slate-500">
              {config.available
                ? 'Select USB FPV receiver source (usually 1 on laptops) and press Start'
                : 'OpenCV not available in bridge server'}
            </div>
          )}
        </div>
      </div>
    </>
  );
}
