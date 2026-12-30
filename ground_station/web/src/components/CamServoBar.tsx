import { useState } from 'react';
import { Crosshair } from 'lucide-react';
import type { CamServoConfig } from '../types';
import { cameraAngleToPwm } from '../utils/format';

interface CamServoBarProps {
  config: CamServoConfig;
  servoRaw: Record<string, number>;
  connected: boolean;
  statusText: string;
  statusOk: boolean | null;
  onSetServo: (channel: number, angle: number) => void;
}

export function CamServoBar({
  config,
  servoRaw,
  connected,
  statusText,
  statusOk,
  onSetServo,
}: CamServoBarProps) {
  const [ch, setCh] = useState(config.default_ch);
  const [angleStr, setAngleStr] = useState(String(config.presets[0]?.angle ?? -90));

  let pwmPreview: string;
  let valid = false;
  try {
    const angle = Number(angleStr.trim());
    if (angleStr.trim() === '') throw new Error('empty');
    pwmPreview = `${cameraAngleToPwm(angle, config)} µs`;
    valid = true;
  } catch {
    pwmPreview = 'invalid';
  }

  const rawVal = servoRaw[String(ch)];

  const handleSend = () => {
    if (!valid || !connected) return;
    onSetServo(ch, Number(angleStr.trim()));
  };

  return (
    <div className="bg-[#0e141c] border border-slate-800/90 rounded-lg px-2.5 py-2 shrink-0 flex flex-col gap-1.5">
      <div className="flex items-center justify-between gap-2">
        <div className="flex items-center gap-1.5">
          <Crosshair className="w-3 h-3 text-sky-400" />
          <span className="text-[10.5px] font-bold uppercase tracking-wider text-slate-200">
            Camera Servo
          </span>
        </div>
        <span
          className={`text-[10px] truncate max-w-[190px] ${
            statusOk === true
              ? 'text-emerald-300'
              : statusOk === false
              ? 'text-rose-300'
              : 'text-slate-400'
          }`}
          title={statusText}
        >
          {statusText}
        </span>
      </div>

      <div className="flex items-center gap-1.5 text-[11px]">
        <select
          value={config.presets.find((p) => String(p.angle) === angleStr)?.angle ?? ''}
          onChange={(e) => {
            if (e.target.value !== '') setAngleStr(e.target.value);
          }}
          className="h-6 bg-[#151d27] border border-slate-700/80 rounded px-1 text-[10.5px] text-slate-100 outline-none focus:border-sky-500 min-w-0 flex-1"
        >
          <option value="" disabled>
            Preset
          </option>
          {config.presets.map((p) => (
            <option key={p.label} value={p.angle}>
              {p.label}
            </option>
          ))}
        </select>

        <input
          value={angleStr}
          onChange={(e) => setAngleStr(e.target.value)}
          onKeyDown={(e) => {
            if (e.key === 'Enter') handleSend();
          }}
          className="h-6 w-12 bg-[#151d27] border border-slate-700/80 rounded px-1 text-right font-mono text-[11px] text-slate-100 outline-none focus:border-sky-500"
        />
        <span className="text-[10px] text-slate-400">°</span>

        <span className={`font-mono text-[10px] font-semibold w-[52px] text-right tabular-nums ${valid ? 'text-emerald-300' : 'text-rose-400'}`}>
          {pwmPreview}
        </span>

        <label className="inline-flex items-center gap-1 text-[10px] text-slate-400 shrink-0">
          Ch
          <input
            type="number"
            min={config.min_ch}
            max={config.max_ch}
            value={ch}
            onChange={(e) => {
              const v = Math.max(config.min_ch, Math.min(config.max_ch, Number(e.target.value) || config.default_ch));
              setCh(v);
            }}
            className="h-6 w-10 bg-[#151d27] border border-slate-700/80 rounded px-1 font-mono text-[11px] text-slate-100 outline-none focus:border-sky-500"
          />
        </label>

        <button
          onClick={handleSend}
          disabled={!connected || !valid}
          className="h-6 px-2.5 rounded text-[10.5px] font-semibold bg-sky-500/20 text-sky-200 border border-sky-400/50 hover:bg-sky-500/30 disabled:opacity-35 cursor-pointer shrink-0"
        >
          Set
        </button>
      </div>

      <div className="flex items-center justify-between text-[9.5px] text-slate-400 font-mono">
        <span>AUX {config.min_ch}–{config.max_ch} · 0°={config.pwm_0deg} / ±90°={config.pwm_90deg} µs</span>
        <span className="text-slate-300">RAW: {rawVal && rawVal > 0 ? `${rawVal} µs` : '--'}</span>
      </div>
    </div>
  );
}
