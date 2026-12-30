import { useEffect, useState } from 'react';
import { X, RotateCcw, Check } from 'lucide-react';
import type { FlagSpecItem, FlagValues } from '../types';
import { buildDefaultFlags } from '../utils/format';

interface FlagEditorModalProps {
  open: boolean;
  title: string;
  spec: FlagSpecItem[];
  values: FlagValues;
  onClose: () => void;
  onApply: (next: FlagValues) => void;
}

export function FlagEditorModal({
  open,
  title,
  spec,
  values,
  onClose,
  onApply,
}: FlagEditorModalProps) {
  const [rows, setRows] = useState<Record<string, { enabled: boolean; value: string }>>({});
  const [filter, setFilter] = useState('');

  useEffect(() => {
    if (!open) return;
    const init: Record<string, { enabled: boolean; value: string }> = {};
    for (const item of spec) {
      const isSet = item.flag in values && values[item.flag] !== undefined;
      init[item.flag] = {
        enabled: isSet,
        value: isSet ? String(values[item.flag]) : item.defaultValue,
      };
    }
    setRows(init);
    setFilter('');
  }, [open, spec, values]);

  useEffect(() => {
    if (!open) return;
    const onKey = (e: KeyboardEvent) => {
      if (e.key === 'Escape') onClose();
    };
    window.addEventListener('keydown', onKey);
    return () => window.removeEventListener('keydown', onKey);
  }, [open, onClose]);

  if (!open) return null;

  const filtered = spec.filter((item) => {
    if (!filter.trim()) return true;
    const q = filter.toLowerCase();
    return item.flag.toLowerCase().includes(q) || item.help.toLowerCase().includes(q);
  });

  const handleReset = () => {
    const defs = buildDefaultFlags(spec);
    const next: Record<string, { enabled: boolean; value: string }> = {};
    for (const item of spec) {
      const isSet = item.flag in defs;
      next[item.flag] = {
        enabled: isSet,
        value: isSet ? String(defs[item.flag]) : item.defaultValue,
      };
    }
    setRows(next);
  };

  const handleApply = () => {
    const out: FlagValues = {};
    for (const item of spec) {
      const row = rows[item.flag];
      if (!row?.enabled) continue;
      if (item.kind === 'bool') {
        out[item.flag] = true;
      } else {
        const txt = row.value.trim();
        if (txt !== '') out[item.flag] = txt;
      }
    }
    onApply(out);
    onClose();
  };

  const enabledCount = Object.values(rows).filter((r) => r.enabled).length;

  return (
    <div className="fixed inset-0 z-[2000] bg-black/70 backdrop-blur-[2px] flex items-center justify-center p-4">
      <div className="w-full max-w-3xl max-h-[82vh] bg-[#0f151d] border border-slate-700/80 rounded-xl shadow-2xl flex flex-col overflow-hidden">
        {/* Header */}
        <div className="px-4 py-3 border-b border-slate-800 flex items-center justify-between gap-3 shrink-0">
          <div>
            <h2 className="text-sm font-bold text-slate-100">{title}</h2>
            <p className="text-[11px] text-slate-400">
              Only checked flags with non-empty values are passed to the Pi script. ({enabledCount} active)
            </p>
          </div>
          <div className="flex items-center gap-2">
            <input
              value={filter}
              onChange={(e) => setFilter(e.target.value)}
              placeholder="Filter flags..."
              className="h-7 w-40 bg-[#151d27] border border-slate-700 rounded px-2 text-[11px] text-slate-100 outline-none focus:border-sky-500"
            />
            <button
              onClick={onClose}
              className="h-7 w-7 rounded flex items-center justify-center text-slate-400 hover:text-slate-100 hover:bg-slate-800 cursor-pointer"
            >
              <X className="w-4 h-4" />
            </button>
          </div>
        </div>

        {/* Scrollable rows */}
        <div className="flex-1 min-h-0 overflow-y-auto panel-scroll divide-y divide-slate-800/70">
          {filtered.map((item) => {
            const row = rows[item.flag] ?? { enabled: false, value: item.defaultValue };
            return (
              <div
                key={item.flag}
                className={`px-4 py-2 grid grid-cols-[190px_190px_1fr] items-center gap-3 text-[11px] ${
                  row.enabled ? 'bg-sky-500/[0.05]' : 'hover:bg-slate-800/30'
                }`}
              >
                <label className="flex items-center gap-2 font-mono text-slate-200 cursor-pointer">
                  <input
                    type="checkbox"
                    checked={row.enabled}
                    onChange={(e) =>
                      setRows((prev) => ({
                        ...prev,
                        [item.flag]: { ...row, enabled: e.target.checked },
                      }))
                    }
                    className="accent-sky-400"
                  />
                  <span className="truncate">{item.flag}</span>
                </label>

                {item.kind === 'bool' ? (
                  <span className="text-[10px] uppercase tracking-wider text-slate-500 italic">
                    boolean switch
                  </span>
                ) : (
                  <input
                    value={row.value}
                    onChange={(e) =>
                      setRows((prev) => ({
                        ...prev,
                        [item.flag]: { enabled: true, value: e.target.value },
                      }))
                    }
                    className="h-7 w-full bg-[#151d27] border border-slate-700/80 rounded px-2 font-mono text-[11px] text-slate-100 outline-none focus:border-sky-500"
                  />
                )}

                <span className="text-slate-400 leading-snug">{item.help}</span>
              </div>
            );
          })}
        </div>

        {/* Footer */}
        <div className="px-4 py-2.5 border-t border-slate-800 bg-[#0b1016] flex items-center justify-between shrink-0">
          <button
            onClick={handleReset}
            className="h-7 px-2.5 rounded text-[11px] text-slate-300 border border-slate-700 hover:border-slate-500 inline-flex items-center gap-1.5 cursor-pointer"
          >
            <RotateCcw className="w-3 h-3" />
            Reset Defaults
          </button>
          <div className="flex items-center gap-2">
            <button
              onClick={onClose}
              className="h-7 px-3 rounded text-[11px] text-slate-300 hover:bg-slate-800 cursor-pointer"
            >
              Cancel
            </button>
            <button
              onClick={handleApply}
              className="h-7 px-3.5 rounded text-[11px] font-semibold bg-sky-500/25 text-sky-200 border border-sky-400/60 hover:bg-sky-500/35 inline-flex items-center gap-1.5 cursor-pointer"
            >
              <Check className="w-3.5 h-3.5" />
              Apply Flags
            </button>
          </div>
        </div>
      </div>
    </div>
  );
}
