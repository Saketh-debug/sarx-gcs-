import { useEffect, useRef, useState } from 'react';
import {
  Terminal,
  MapPin,
  MessageSquare,
  ChevronRight,
  Trash2,
  RefreshCw,
  Send,
  Plus,
  Download,
  Upload,
  Square,
  Play,
  FolderOpen,
} from 'lucide-react';
import type { LogSessionStatus, SurvivorEntry } from '../types';
import { missionLogTitle, visionLogTitle } from '../utils/format';
import { SplitHandle } from './SplitHandle';

export type WorkspaceTab = 'consoles' | 'survivors' | 'messages' | 'shell';

interface BottomWorkspaceProps {
  tab: WorkspaceTab;
  onTabChange: (t: WorkspaceTab) => void;
  scoutScript: string;
  missionScript: string;
  scoutLogs: string[];
  missionLogs: string[];
  messages: string[];
  shellLogs: string[];
  survivors: SurvivorEntry[];
  connected: boolean;
  uploadingTargets: boolean;
  logStatus: LogSessionStatus | null;
  onOpenLogsFolder: () => void;
  onClearScoutLogs: () => void;
  onClearMissionLogs: () => void;
  onClearMessages: () => void;
  onClearShellLogs: () => void;
  onRefreshStatus: () => void;
  onRunShell: (cmd: string) => void;
  onCancelShell: () => void;
  onToggleSurvivor: (id: number) => void;
  onSetAllSurvivorsSend: (send: boolean) => void;
  onAddManualSurvivor: (lat: number, lon: number) => void;
  onRemoveSurvivor: (id: number) => void;
  onClearSurvivors: () => void;
  onSyncSurvivors: () => void;
  onUploadTargets: () => void;
  onExportSurvivors: () => void;
  onImportSurvivorsFile: (file: File) => void;
  onFocusSurvivor: (id: number) => void;
}

export function BottomWorkspace({
  tab,
  onTabChange,
  scoutScript,
  missionScript,
  scoutLogs,
  missionLogs,
  messages,
  shellLogs,
  survivors,
  connected,
  uploadingTargets,
  logStatus,
  onOpenLogsFolder,
  onClearScoutLogs,
  onClearMissionLogs,
  onClearMessages,
  onClearShellLogs,
  onRefreshStatus,
  onRunShell,
  onCancelShell,
  onToggleSurvivor,
  onSetAllSurvivorsSend,
  onAddManualSurvivor,
  onRemoveSurvivor,
  onClearSurvivors,
  onSyncSurvivors,
  onUploadTargets,
  onExportSurvivors,
  onImportSurvivorsFile,
  onFocusSurvivor,
}: BottomWorkspaceProps) {
  const scoutEndRef = useRef<HTMLDivElement>(null);
  const missionEndRef = useRef<HTMLDivElement>(null);
  const shellEndRef = useRef<HTMLDivElement>(null);
  const importRef = useRef<HTMLInputElement>(null);

  const [shellInput, setShellInput] = useState('');
  const [shellHistory, setShellHistory] = useState<string[]>([]);
  const [histIdx, setHistIdx] = useState(0);
  const [showAddCoord, setShowAddCoord] = useState(false);
  const [coordInput, setCoordInput] = useState('');
  const [consoleSplitPct, setConsoleSplitPct] = useState(() => {
    const saved = Number(localStorage.getItem('sarx.consoleSplitPct'));
    return Number.isFinite(saved) && saved >= 20 && saved <= 80 ? saved : 50;
  });
  const consoleWrapRef = useRef<HTMLDivElement>(null);

  const handleConsoleDrag = (dx: number) => {
    const w = consoleWrapRef.current?.clientWidth || 800;
    setConsoleSplitPct((prev) => {
      const next = Math.max(20, Math.min(80, prev + (dx / w) * 100));
      localStorage.setItem('sarx.consoleSplitPct', String(next.toFixed(1)));
      return next;
    });
  };

  useEffect(() => {
    if (tab === 'consoles') scoutEndRef.current?.scrollIntoView({ behavior: 'auto' });
  }, [scoutLogs, tab]);

  useEffect(() => {
    if (tab === 'consoles') missionEndRef.current?.scrollIntoView({ behavior: 'auto' });
  }, [missionLogs, tab]);

  useEffect(() => {
    if (tab === 'shell') shellEndRef.current?.scrollIntoView({ behavior: 'auto' });
  }, [shellLogs, tab]);

  const handleShellRun = () => {
    const cleaned = shellInput.trim();
    if (!cleaned || !connected) return;
    setShellHistory((prev) => {
      const next = prev[prev.length - 1] === cleaned ? prev : [...prev.slice(-49), cleaned];
      setHistIdx(next.length);
      return next;
    });
    setShellInput('');
    onRunShell(cleaned);
  };

  const handleAddCoord = () => {
    const parts = coordInput.split(',').map((p) => p.trim());
    if (parts.length !== 2) return;
    const lat = Number(parts[0]);
    const lon = Number(parts[1]);
    if (!Number.isFinite(lat) || !Number.isFinite(lon)) return;
    onAddManualSurvivor(lat, lon);
    setCoordInput('');
    setShowAddCoord(false);
  };

  const tabBtn = (id: WorkspaceTab, label: string, icon: React.ReactNode, badge?: number) => (
    <button
      onClick={() => onTabChange(id)}
      className={`h-8 px-3 text-[11px] font-semibold inline-flex items-center gap-1.5 border-b-2 transition cursor-pointer ${
        tab === id
          ? 'border-sky-400 text-sky-200 bg-sky-500/[0.06]'
          : 'border-transparent text-slate-400 hover:text-slate-200 hover:bg-slate-800/40'
      }`}
    >
      {icon}
      <span>{label}</span>
      {badge !== undefined && badge > 0 && (
        <span className="px-1.5 py-0 rounded-full text-[9px] font-bold bg-rose-500/25 text-rose-200 border border-rose-500/40 tabular-nums">
          {badge}
        </span>
      )}
    </button>
  );

  return (
    <div className="flex-1 min-h-0 bg-[#0e141c] border border-slate-800/90 rounded-lg flex flex-col overflow-hidden">
      {/* Tab bar */}
      <div className="h-8 bg-[#0b1118] border-b border-slate-800/90 flex items-center justify-between px-1 shrink-0">
        <div className="flex items-center">
          {tabBtn('consoles', 'Consoles', <Terminal className="w-3 h-3" />)}
          {tabBtn('survivors', 'Survivors / Targets', <MapPin className="w-3 h-3" />, survivors.length)}
          {tabBtn('messages', 'Pixhawk Messages', <MessageSquare className="w-3 h-3" />, messages.length)}
          {tabBtn('shell', 'Pi Shell', <ChevronRight className="w-3 h-3" />)}
        </div>

        <div className="flex items-center gap-1 pr-1.5">
          {tab === 'consoles' && (
            <button
              onClick={onRefreshStatus}
              disabled={!connected}
              className="h-6 px-2 rounded text-[10px] bg-[#141c26] border border-slate-700/80 text-slate-300 hover:text-sky-200 disabled:opacity-35 inline-flex items-center gap-1 cursor-pointer"
            >
              <RefreshCw className="w-2.5 h-2.5" />
              Status
            </button>
          )}
          <button
            onClick={onOpenLogsFolder}
            disabled={!logStatus}
            title={
              logStatus
                ? `Active log session: ${logStatus.session_dir}\nClick to open folder (${logStatus.file_count} files)`
                : 'Log recorder waiting for bridge...'
            }
            className="h-6 px-2 rounded text-[10px] bg-[#141c26] border border-slate-700/80 text-emerald-300 hover:border-emerald-500/50 hover:text-emerald-200 disabled:opacity-35 inline-flex items-center gap-1 cursor-pointer"
          >
            <span
              className={`w-1.5 h-1.5 rounded-full ${
                logStatus?.enabled ? 'bg-emerald-400' : 'bg-slate-500'
              }`}
            />
            <FolderOpen className="w-2.5 h-2.5" />
            Logs
          </button>
        </div>
      </div>

      {/* Tab Body */}
      <div className="flex-1 min-h-0 overflow-hidden flex flex-col">
        {tab === 'consoles' && (
          <div ref={consoleWrapRef} className="flex-1 min-h-0 flex">
            {/* Vision Terminal */}
            <div style={{ width: `${consoleSplitPct}%` }} className="flex flex-col min-h-0 min-w-0 shrink-0">
              <div className="h-6 px-2.5 bg-[#0b1016] border-b border-slate-800/70 flex items-center justify-between shrink-0">
                <span className="text-[10px] font-semibold text-slate-300 truncate">
                  {visionLogTitle(scoutScript)} <span className="text-slate-500 font-mono">({scoutScript})</span>
                </span>
                <button
                  onClick={onClearScoutLogs}
                  className="text-[9.5px] text-slate-400 hover:text-rose-300 inline-flex items-center gap-0.5 cursor-pointer"
                >
                  <Trash2 className="w-2.5 h-2.5" /> Clear
                </button>
              </div>
              <div className="flex-1 min-h-0 overflow-y-auto panel-scroll bg-[#080c11] p-2 font-mono text-[10.5px] leading-relaxed text-slate-200 select-text">
                {scoutLogs.length === 0 ? (
                  <div className="text-slate-600 italic">Waiting for vision output...</div>
                ) : (
                  scoutLogs.map((line, i) => (
                    <div
                      key={i}
                      className={
                        line.includes('[SURVIVOR')
                          ? 'text-emerald-300 font-semibold'
                          : line.includes('[Bridge ERR]') || line.toLowerCase().includes('error')
                          ? 'text-rose-300'
                          : 'text-slate-300'
                      }
                    >
                      {line}
                    </div>
                  ))
                )}
                <div ref={scoutEndRef} />
              </div>
            </div>

            <SplitHandle
              direction="col"
              onDrag={handleConsoleDrag}
              onDoubleClick={() => {
                setConsoleSplitPct(50);
                localStorage.setItem('sarx.consoleSplitPct', '50');
              }}
              title="Resize Vision / Mission consoles (double-click to reset)"
            />

            {/* Mission Terminal */}
            <div className="flex-1 flex flex-col min-h-0 min-w-0">
              <div className="h-6 px-2.5 bg-[#0b1016] border-b border-slate-800/70 flex items-center justify-between shrink-0">
                <span className="text-[10px] font-semibold text-slate-300 truncate">
                  {missionLogTitle(missionScript)} <span className="text-slate-500 font-mono">({missionScript})</span>
                </span>
                <button
                  onClick={onClearMissionLogs}
                  className="text-[9.5px] text-slate-400 hover:text-rose-300 inline-flex items-center gap-0.5 cursor-pointer"
                >
                  <Trash2 className="w-2.5 h-2.5" /> Clear
                </button>
              </div>
              <div className="flex-1 min-h-0 overflow-y-auto panel-scroll bg-[#080c11] p-2 font-mono text-[10.5px] leading-relaxed text-slate-200 select-text">
                {missionLogs.length === 0 ? (
                  <div className="text-slate-600 italic">Waiting for mission output...</div>
                ) : (
                  missionLogs.map((line, i) => (
                    <div
                      key={i}
                      className={
                        line.includes('[SURVIVOR') || line.includes('Reached WP')
                          ? 'text-sky-300'
                          : line.includes('[Bridge ERR]') || line.toLowerCase().includes('error')
                          ? 'text-rose-300'
                          : 'text-slate-300'
                      }
                    >
                      {line}
                    </div>
                  ))
                )}
                <div ref={missionEndRef} />
              </div>
            </div>
          </div>
        )}

        {tab === 'survivors' && (
          <div className="flex-1 min-h-0 flex flex-col">
            <div className="flex-1 min-h-0 overflow-y-auto panel-scroll">
              <table className="w-full text-[11px] border-collapse">
                <thead className="sticky top-0 bg-[#0b1016] text-[10px] uppercase tracking-wider text-slate-400 border-b border-slate-800">
                  <tr>
                    <th className="py-1.5 px-2 text-left w-10">ID</th>
                    <th className="py-1.5 px-2 text-left">Latitude</th>
                    <th className="py-1.5 px-2 text-left">Longitude</th>
                    <th className="py-1.5 px-2 text-center">Conf</th>
                    <th className="py-1.5 px-2 text-center">Time</th>
                    <th className="py-1.5 px-2 text-center">Send</th>
                    <th className="py-1.5 px-2 text-center">Status</th>
                    <th className="py-1.5 px-2 text-right w-14"></th>
                  </tr>
                </thead>
                <tbody className="divide-y divide-slate-800/60 font-mono tabular-nums">
                  {survivors.length === 0 ? (
                    <tr>
                      <td colSpan={8} className="py-8 text-center text-slate-500 font-sans">
                        No survivors marked yet. Detected coordinates appear here and on the map automatically.
                      </td>
                    </tr>
                  ) : (
                    survivors.map((s) => (
                      <tr
                        key={s.id}
                        onClick={() => onFocusSurvivor(s.id)}
                        className="hover:bg-sky-500/[0.07] cursor-pointer"
                      >
                        <td className="py-1 px-2 font-bold text-rose-300">#{s.id}</td>
                        <td className="py-1 px-2 text-slate-200">{s.lat.toFixed(7)}</td>
                        <td className="py-1 px-2 text-slate-200">{s.lon.toFixed(7)}</td>
                        <td className="py-1 px-2 text-center text-slate-300">{s.conf.toFixed(2)}</td>
                        <td className="py-1 px-2 text-center text-slate-400">{s.time}</td>
                        <td className="py-1 px-2 text-center">
                          <button
                            onClick={(e) => {
                              e.stopPropagation();
                              onToggleSurvivor(s.id);
                            }}
                            className={`px-1.5 py-0.5 rounded text-[9.5px] font-sans font-semibold border cursor-pointer ${
                              s.send
                                ? 'bg-emerald-500/15 text-emerald-300 border-emerald-500/40'
                                : 'bg-slate-800 text-slate-400 border-slate-700'
                            }`}
                          >
                            {s.send ? 'Yes' : 'Skip'}
                          </button>
                        </td>
                        <td className="py-1 px-2 text-center font-sans">
                          <span
                            className={`text-[10px] font-semibold ${
                              s.status === 'Uploaded'
                                ? 'text-emerald-300'
                                : s.status === 'Out of Bounds'
                                ? 'text-rose-400'
                                : 'text-amber-300'
                            }`}
                          >
                            {s.status}
                          </span>
                        </td>
                        <td className="py-1 px-2 text-right">
                          <button
                            onClick={(e) => {
                              e.stopPropagation();
                              onRemoveSurvivor(s.id);
                            }}
                            className="text-slate-500 hover:text-rose-300 cursor-pointer"
                            title="Remove"
                          >
                            <Trash2 className="w-3 h-3 inline" />
                          </button>
                        </td>
                      </tr>
                    ))
                  )}
                </tbody>
              </table>
            </div>

            {/* Inline add coord drawer */}
            {showAddCoord && (
              <div className="px-2.5 py-1.5 bg-[#0b1016] border-t border-slate-800 flex items-center gap-2 shrink-0">
                <input
                  value={coordInput}
                  onChange={(e) => setCoordInput(e.target.value)}
                  onKeyDown={(e) => {
                    if (e.key === 'Enter') handleAddCoord();
                    if (e.key === 'Escape') setShowAddCoord(false);
                  }}
                  placeholder="lat,lon (e.g. 17.519526,78.366561)"
                  className="h-6 flex-1 bg-[#151d27] border border-slate-700 rounded px-2 font-mono text-[11px] text-slate-100 outline-none focus:border-sky-500"
                  autoFocus
                />
                <button
                  onClick={handleAddCoord}
                  className="h-6 px-2.5 rounded bg-sky-500/20 border border-sky-400/50 text-sky-200 text-[10px] font-semibold cursor-pointer"
                >
                  Add
                </button>
                <button
                  onClick={() => setShowAddCoord(false)}
                  className="h-6 px-2 rounded text-slate-400 hover:text-slate-200 text-[10px] cursor-pointer"
                >
                  Cancel
                </button>
              </div>
            )}

            {/* Action bar */}
            <div className="px-2 py-1.5 bg-[#0b1118] border-t border-slate-800 flex flex-wrap items-center justify-between gap-1.5 shrink-0 text-[10px]">
              <div className="flex items-center gap-1">
                <button onClick={() => onSetAllSurvivorsSend(true)} className="h-6 px-2 rounded bg-[#141c26] border border-slate-700 text-slate-300 hover:text-sky-200 cursor-pointer">
                  All
                </button>
                <button onClick={() => onSetAllSurvivorsSend(false)} className="h-6 px-2 rounded bg-[#141c26] border border-slate-700 text-slate-300 hover:text-sky-200 cursor-pointer">
                  None
                </button>
                <button onClick={() => setShowAddCoord((v) => !v)} className="h-6 px-2 rounded bg-[#141c26] border border-slate-700 text-slate-300 hover:text-sky-200 inline-flex items-center gap-1 cursor-pointer">
                  <Plus className="w-2.5 h-2.5" /> Add
                </button>
                <button onClick={onClearSurvivors} className="h-6 px-2 rounded bg-[#141c26] border border-slate-700 text-slate-400 hover:text-rose-300 cursor-pointer">
                  Clear
                </button>
              </div>

              <div className="flex items-center gap-1">
                <input
                  ref={importRef}
                  type="file"
                  accept=".csv,.json"
                  className="hidden"
                  onChange={(e) => {
                    const f = e.target.files?.[0];
                    if (f) onImportSurvivorsFile(f);
                    e.target.value = '';
                  }}
                />
                <button onClick={() => importRef.current?.click()} className="h-6 px-2 rounded bg-[#141c26] border border-slate-700 text-slate-300 hover:text-sky-200 inline-flex items-center gap-1 cursor-pointer">
                  <Upload className="w-2.5 h-2.5" /> Import
                </button>
                <button onClick={onExportSurvivors} className="h-6 px-2 rounded bg-[#141c26] border border-slate-700 text-slate-300 hover:text-sky-200 inline-flex items-center gap-1 cursor-pointer">
                  <Download className="w-2.5 h-2.5" /> Export
                </button>
                <button onClick={onSyncSurvivors} disabled={!connected} className="h-6 px-2 rounded bg-[#141c26] border border-slate-700 text-slate-300 hover:text-sky-200 disabled:opacity-35 inline-flex items-center gap-1 cursor-pointer">
                  <RefreshCw className="w-2.5 h-2.5" /> Sync
                </button>
                <button
                  onClick={onUploadTargets}
                  disabled={!connected || uploadingTargets}
                  className="h-6 px-2.5 rounded bg-emerald-500/20 border border-emerald-500/45 text-emerald-200 hover:bg-emerald-500/30 font-semibold disabled:opacity-35 inline-flex items-center gap-1 cursor-pointer"
                >
                  <Send className="w-2.5 h-2.5" />
                  Send Targets → Pi
                </button>
              </div>
            </div>
          </div>
        )}

        {tab === 'messages' && (
          <div className="flex-1 min-h-0 flex flex-col">
            <div className="flex-1 min-h-0 overflow-y-auto panel-scroll bg-[#080c11] p-2 font-mono text-[10.5px] leading-relaxed select-text">
              {messages.length === 0 ? (
                <div className="text-slate-600 italic">No Pixhawk STATUSTEXT messages yet.</div>
              ) : (
                messages.map((m, i) => (
                  <div key={i} className="text-amber-100/90 border-b border-slate-800/40 py-0.5">
                    {m}
                  </div>
                ))
              )}
            </div>
            <div className="px-2 py-1 bg-[#0b1118] border-t border-slate-800 flex justify-end shrink-0">
              <button onClick={onClearMessages} className="h-6 px-2 rounded text-[10px] text-slate-400 hover:text-rose-300 inline-flex items-center gap-1 cursor-pointer">
                <Trash2 className="w-2.5 h-2.5" /> Clear Messages
              </button>
            </div>
          </div>
        )}

        {tab === 'shell' && (
          <div className="flex-1 min-h-0 flex flex-col">
            <div className="flex-1 min-h-0 overflow-y-auto panel-scroll bg-[#06090d] p-2 font-mono text-[10.5px] leading-relaxed text-sky-100/90 select-text">
              {shellLogs.length === 0 ? (
                <div className="text-slate-600 italic">Send a one-shot shell command to the Pi over ESP telemetry...</div>
              ) : (
                shellLogs.map((l, i) => <div key={i}>{l}</div>)
              )}
              <div ref={shellEndRef} />
            </div>
            <div className="px-2 py-1.5 bg-[#0b1118] border-t border-slate-800 flex items-center gap-1.5 shrink-0">
              <span className="font-mono font-bold text-emerald-400 text-[12px]">$</span>
              <input
                value={shellInput}
                onChange={(e) => setShellInput(e.target.value)}
                onKeyDown={(e) => {
                  if (e.key === 'Enter') handleShellRun();
                  if (e.key === 'ArrowUp' && shellHistory.length) {
                    e.preventDefault();
                    const nextIdx = Math.max(0, histIdx - 1);
                    setHistIdx(nextIdx);
                    setShellInput(shellHistory[nextIdx]);
                  }
                  if (e.key === 'ArrowDown' && shellHistory.length) {
                    e.preventDefault();
                    const nextIdx = Math.min(shellHistory.length, histIdx + 1);
                    setHistIdx(nextIdx);
                    setShellInput(nextIdx >= shellHistory.length ? '' : shellHistory[nextIdx]);
                  }
                }}
                placeholder="ls -la pi_scripts/"
                className="h-7 flex-1 bg-[#121922] border border-slate-700 rounded px-2 font-mono text-[11px] text-slate-100 outline-none focus:border-sky-500"
              />
              <button
                onClick={handleShellRun}
                disabled={!connected}
                className="h-7 px-2.5 rounded bg-emerald-500/20 border border-emerald-500/45 text-emerald-200 text-[10.5px] font-semibold disabled:opacity-35 inline-flex items-center gap-1 cursor-pointer"
              >
                <Play className="w-2.5 h-2.5" /> Run
              </button>
              <button
                onClick={onCancelShell}
                disabled={!connected}
                className="h-7 px-2.5 rounded bg-rose-500/15 border border-rose-500/40 text-rose-200 text-[10.5px] font-semibold disabled:opacity-35 inline-flex items-center gap-1 cursor-pointer"
              >
                <Square className="w-2.5 h-2.5" /> Stop
              </button>
              <button
                onClick={onClearShellLogs}
                className="h-7 px-2 rounded bg-[#141c26] border border-slate-700 text-slate-400 hover:text-slate-200 text-[10.5px] cursor-pointer"
              >
                Clear
              </button>
            </div>
          </div>
        )}
      </div>
    </div>
  );
}
