import { Play, Square, SlidersHorizontal, Upload } from 'lucide-react';
import { useRef } from 'react';
import type { FlagSpecItem, FlagValues, ProcessStatus } from '../types';
import {
  missionButtonLabels,
  missionCardTitle,
  safeBuildPreview,
  visionButtonLabels,
  visionCardTitle,
} from '../utils/format';

interface VisionCardProps {
  scripts: string[];
  activeScript: string;
  spec: FlagSpecItem[];
  flags: FlagValues;
  status: ProcessStatus;
  controlsEnabled: boolean;
  onScriptChange: (script: string) => void;
  onQuickChange: (patch: FlagValues) => void;
  onEditFlags: () => void;
  onStart: () => void;
  onStop: () => void;
}

export function VisionCard({
  scripts,
  activeScript,
  spec,
  flags,
  status,
  controlsEnabled,
  onScriptChange,
  onQuickChange,
  onEditFlags,
  onStart,
  onStop,
}: VisionCardProps) {
  const [startLbl, stopLbl] = visionButtonLabels(activeScript);
  const preview = safeBuildPreview(activeScript, spec, flags);
  const statusText = !status.known
    ? 'UNKNOWN'
    : status.running
    ? 'RUNNING'
    : status.code !== null
    ? `STOPPED (${status.code})`
    : 'STOPPED';

  return (
    <div className="h-full bg-[#0e141c] border border-slate-800/90 rounded-lg p-2.5 flex flex-col justify-between gap-1.5 min-w-0 overflow-hidden">
      <div className="flex items-center justify-between gap-2">
        <div className="flex items-center gap-2 min-w-0">
          <span className="text-[11px] font-bold uppercase tracking-wider text-slate-200 truncate">
            1. {visionCardTitle(activeScript)}
          </span>
          <span
            className={`px-1.5 py-0.5 rounded text-[9px] font-bold tracking-wider border shrink-0 ${
              status.running
                ? 'bg-emerald-500/15 text-emerald-300 border-emerald-500/40'
                : status.known
                ? 'bg-rose-500/15 text-rose-300 border-rose-500/35'
                : 'bg-slate-800/80 text-slate-400 border-slate-700'
            }`}
          >
            {statusText}
          </span>
        </div>
        <button
          onClick={onEditFlags}
          className="h-6 px-2 rounded text-[10px] font-medium bg-[#161e28] border border-slate-700/80 text-slate-300 hover:border-sky-500/60 hover:text-sky-200 inline-flex items-center gap-1 shrink-0 cursor-pointer"
        >
          <SlidersHorizontal className="w-2.5 h-2.5" />
          Flags
        </button>
      </div>

      {/* Script + quick options */}
      <div className="flex flex-wrap items-center gap-x-2.5 gap-y-1 text-[11px]">
        <select
          value={activeScript}
          onChange={(e) => onScriptChange(e.target.value)}
          className="h-6 bg-[#151d27] border border-slate-700/80 rounded px-1.5 text-[11px] font-mono text-slate-100 outline-none focus:border-sky-500 max-w-[185px]"
        >
          {scripts.map((s) => (
            <option key={s} value={s}>
              {s}
            </option>
          ))}
        </select>

        <label className="inline-flex items-center gap-1 text-slate-300 cursor-pointer">
          <input
            type="checkbox"
            checked={Boolean(flags['--standby'])}
            onChange={(e) => onQuickChange({ '--standby': e.target.checked })}
            className="accent-sky-400"
          />
          <span className="text-[10px]">Standby</span>
        </label>

        <label className="inline-flex items-center gap-1 text-slate-400">
          <span className="text-[10px]">FPS</span>
          <input
            value={String(flags['--fps'] ?? '')}
            onChange={(e) => onQuickChange({ '--fps': e.target.value })}
            className="h-6 w-10 bg-[#151d27] border border-slate-700/80 rounded px-1 text-[11px] tabular-nums text-slate-100 outline-none focus:border-sky-500"
          />
        </label>

        <label className="inline-flex items-center gap-1 text-slate-400">
          <span className="text-[10px]">Conf</span>
          <input
            value={String(flags['--conf'] ?? '')}
            onChange={(e) => onQuickChange({ '--conf': e.target.value })}
            placeholder="0.25"
            className="h-6 w-12 bg-[#151d27] border border-slate-700/80 rounded px-1 text-[11px] tabular-nums text-slate-100 outline-none focus:border-sky-500"
          />
        </label>
      </div>

      {/* Preview line */}
      <div
        title={preview}
        className="font-mono text-[9.5px] text-slate-400 bg-[#090d13] border border-slate-800/80 rounded px-2 py-0.5 truncate"
      >
        $ {preview}
      </div>

      {/* Actions */}
      <div className="grid grid-cols-2 gap-1.5">
        <button
          onClick={onStart}
          disabled={!controlsEnabled}
          className="h-7 rounded text-[11px] font-semibold bg-emerald-500/20 text-emerald-200 border border-emerald-500/45 hover:bg-emerald-500/30 disabled:opacity-35 inline-flex items-center justify-center gap-1.5 cursor-pointer"
        >
          <Play className="w-3 h-3" />
          {startLbl}
        </button>
        <button
          onClick={onStop}
          disabled={!controlsEnabled}
          className="h-7 rounded text-[11px] font-semibold bg-rose-500/15 text-rose-200 border border-rose-500/40 hover:bg-rose-500/25 disabled:opacity-35 inline-flex items-center justify-center gap-1.5 cursor-pointer"
        >
          <Square className="w-3 h-3" />
          {stopLbl}
        </button>
      </div>
    </div>
  );
}

interface MissionCardProps {
  scripts: string[];
  activeScript: string;
  spec: FlagSpecItem[];
  flags: FlagValues;
  status: ProcessStatus;
  kmlFiles: string[];
  targetFiles: string[];
  controlsEnabled: boolean;
  uploadingKml: boolean;
  onScriptChange: (script: string) => void;
  onQuickChange: (patch: FlagValues) => void;
  onUploadKmlFile: (file: File) => void;
  onEditFlags: () => void;
  onStart: () => void;
  onStop: () => void;
}

export function MissionCard({
  scripts,
  activeScript,
  spec,
  flags,
  status,
  kmlFiles,
  targetFiles,
  controlsEnabled,
  uploadingKml,
  onScriptChange,
  onQuickChange,
  onUploadKmlFile,
  onEditFlags,
  onStart,
  onStop,
}: MissionCardProps) {
  const fileRef = useRef<HTMLInputElement>(null);
  const isDelivery = activeScript === 'payload_delivery.py';
  const [startLbl, stopLbl] = missionButtonLabels(activeScript);
  const preview = safeBuildPreview(activeScript, spec, flags);
  const statusText = !status.known
    ? 'UNKNOWN'
    : status.running
    ? 'RUNNING'
    : status.code !== null
    ? `STOPPED (${status.code})`
    : 'STOPPED';

  return (
    <div className="h-full bg-[#0e141c] border border-slate-800/90 rounded-lg p-2.5 flex flex-col justify-between gap-1.5 min-w-0 overflow-hidden">
      <div className="flex items-center justify-between gap-2">
        <div className="flex items-center gap-2 min-w-0">
          <span className="text-[11px] font-bold uppercase tracking-wider text-slate-200 truncate">
            2. {missionCardTitle(activeScript)}
          </span>
          <span
            className={`px-1.5 py-0.5 rounded text-[9px] font-bold tracking-wider border shrink-0 ${
              status.running
                ? 'bg-emerald-500/15 text-emerald-300 border-emerald-500/40'
                : status.known
                ? 'bg-rose-500/15 text-rose-300 border-rose-500/35'
                : 'bg-slate-800/80 text-slate-400 border-slate-700'
            }`}
          >
            {statusText}
          </span>
        </div>
        <div className="flex items-center gap-1.5 shrink-0">
          <select
            value={activeScript}
            onChange={(e) => onScriptChange(e.target.value)}
            className="h-6 bg-[#151d27] border border-slate-700/80 rounded px-1.5 text-[10.5px] font-mono text-slate-100 outline-none focus:border-sky-500 max-w-[165px]"
          >
            {scripts.map((s) => (
              <option key={s} value={s}>
                {s}
              </option>
            ))}
          </select>
          <button
            onClick={onEditFlags}
            className="h-6 px-2 rounded text-[10px] font-medium bg-[#161e28] border border-slate-700/80 text-slate-300 hover:border-sky-500/60 hover:text-sky-200 inline-flex items-center gap-1 cursor-pointer"
          >
            <SlidersHorizontal className="w-2.5 h-2.5" />
            All Flags
          </button>
        </div>
      </div>

      {/* Quick controls */}
      {isDelivery ? (
        <div className="flex flex-wrap items-center gap-x-2 gap-y-1 text-[11px]">
          <label className="inline-flex items-center gap-1 text-slate-400">
            <span className="text-[10px]">Targets</span>
            <select
              value={String(flags['--targets'] ?? '')}
              onChange={(e) => onQuickChange({ '--targets': e.target.value })}
              className="h-6 bg-[#151d27] border border-slate-700/80 rounded px-1 text-[10.5px] font-mono text-slate-100 outline-none focus:border-sky-500 max-w-[138px]"
            >
              {targetFiles.map((t) => (
                <option key={t} value={t}>
                  {t}
                </option>
              ))}
            </select>
          </label>
          <label className="inline-flex items-center gap-1 text-slate-400">
            <span className="text-[10px]">Alt</span>
            <input
              value={String(flags['--alt'] ?? '')}
              onChange={(e) => onQuickChange({ '--alt': e.target.value })}
              className="h-6 w-10 bg-[#151d27] border border-slate-700/80 rounded px-1 text-[11px] tabular-nums text-slate-100 outline-none focus:border-sky-500"
            />
          </label>
          <label className="inline-flex items-center gap-1 text-slate-400">
            <span className="text-[10px]">Drop</span>
            <input
              value={String(flags['--drop-alt'] ?? '')}
              onChange={(e) => onQuickChange({ '--drop-alt': e.target.value })}
              className="h-6 w-10 bg-[#151d27] border border-slate-700/80 rounded px-1 text-[11px] tabular-nums text-slate-100 outline-none focus:border-sky-500"
            />
          </label>
          <label className="inline-flex items-center gap-1 text-slate-400">
            <span className="text-[10px]">Servos</span>
            <input
              value={String(flags['--servo-channels'] ?? '')}
              onChange={(e) => onQuickChange({ '--servo-channels': e.target.value })}
              className="h-6 w-[72px] bg-[#151d27] border border-slate-700/80 rounded px-1 text-[10.5px] font-mono text-slate-100 outline-none focus:border-sky-500"
            />
          </label>
          <label className="inline-flex items-center gap-1 text-slate-400">
            <span className="text-[10px]">Dly</span>
            <input
              value={String(flags['--delay'] ?? '')}
              onChange={(e) => onQuickChange({ '--delay': e.target.value })}
              className="h-6 w-9 bg-[#151d27] border border-slate-700/80 rounded px-1 text-[11px] tabular-nums text-slate-100 outline-none focus:border-sky-500"
            />
          </label>
          <label className="inline-flex items-center gap-1 text-slate-300 cursor-pointer">
            <input
              type="checkbox"
              checked={Boolean(flags['--dry-run'])}
              onChange={(e) => onQuickChange({ '--dry-run': e.target.checked })}
              className="accent-amber-400"
            />
            <span className="text-[10px]">Dry</span>
          </label>
        </div>
      ) : (
        <div className="flex flex-wrap items-center gap-x-2 gap-y-1 text-[11px]">
          <label className="inline-flex items-center gap-1 text-slate-400">
            <span className="text-[10px]">KML</span>
            <select
              value={String(flags['--kml'] ?? '')}
              onChange={(e) => onQuickChange({ '--kml': e.target.value })}
              className="h-6 bg-[#151d27] border border-slate-700/80 rounded px-1 text-[10.5px] font-mono text-slate-100 outline-none focus:border-sky-500 max-w-[155px]"
            >
              {!kmlFiles.includes(String(flags['--kml'] ?? '')) && flags['--kml'] ? (
                <option value={String(flags['--kml'])}>{String(flags['--kml'])}</option>
              ) : null}
              {kmlFiles.map((k) => (
                <option key={k} value={k}>
                  {k}
                </option>
              ))}
            </select>
          </label>
          <input
            ref={fileRef}
            type="file"
            accept=".kml"
            className="hidden"
            onChange={(e) => {
              const f = e.target.files?.[0];
              if (f) onUploadKmlFile(f);
              e.target.value = '';
            }}
          />
          <button
            onClick={() => fileRef.current?.click()}
            disabled={uploadingKml}
            title="Load a KML file (uploads to Pi when connected, always previews on map)"
            className="h-6 px-1.5 rounded text-[10px] bg-[#161e28] border border-slate-700/80 text-slate-300 hover:border-sky-500/60 hover:text-sky-200 inline-flex items-center gap-1 cursor-pointer disabled:opacity-40"
          >
            <Upload className="w-2.5 h-2.5" />
            {uploadingKml ? '...' : 'KML'}
          </button>

          <label className="inline-flex items-center gap-1 text-slate-400">
            <span className="text-[10px]">Alt</span>
            <input
              value={String(flags['--alt'] ?? '')}
              onChange={(e) => onQuickChange({ '--alt': e.target.value })}
              className="h-6 w-10 bg-[#151d27] border border-slate-700/80 rounded px-1 text-[11px] tabular-nums text-slate-100 outline-none focus:border-sky-500"
            />
          </label>

          <label className="inline-flex items-center gap-1 text-slate-400">
            <span className="text-[10px]">Delay</span>
            <input
              value={String(flags['--delay'] ?? '')}
              onChange={(e) => onQuickChange({ '--delay': e.target.value })}
              className="h-6 w-9 bg-[#151d27] border border-slate-700/80 rounded px-1 text-[11px] tabular-nums text-slate-100 outline-none focus:border-sky-500"
            />
          </label>

          <label className="inline-flex items-center gap-1 text-slate-300 cursor-pointer">
            <input
              type="checkbox"
              checked={Boolean(flags['--dry-run'])}
              onChange={(e) => onQuickChange({ '--dry-run': e.target.checked })}
              className="accent-amber-400"
            />
            <span className="text-[10px]">Dry Run</span>
          </label>
        </div>
      )}

      {/* Preview line */}
      <div
        title={preview}
        className="font-mono text-[9.5px] text-slate-400 bg-[#090d13] border border-slate-800/80 rounded px-2 py-0.5 truncate"
      >
        $ {preview}
      </div>

      {/* Actions */}
      <div className="grid grid-cols-2 gap-1.5">
        <button
          onClick={onStart}
          disabled={!controlsEnabled}
          className="h-7 rounded text-[11px] font-semibold bg-emerald-500/20 text-emerald-200 border border-emerald-500/45 hover:bg-emerald-500/30 disabled:opacity-35 inline-flex items-center justify-center gap-1.5 cursor-pointer"
        >
          <Play className="w-3 h-3" />
          {startLbl}
        </button>
        <button
          onClick={onStop}
          disabled={!controlsEnabled}
          className="h-7 rounded text-[11px] font-semibold bg-rose-500/15 text-rose-200 border border-rose-500/40 hover:bg-rose-500/25 disabled:opacity-35 inline-flex items-center justify-center gap-1.5 cursor-pointer"
        >
          <Square className="w-3 h-3" />
          {stopLbl}
        </button>
      </div>
    </div>
  );
}
