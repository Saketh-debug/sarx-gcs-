import type { TelemetryData } from '../types';
import { fmtNum, fmtSigned } from '../utils/format';

interface AttitudeHudProps {
  tlm: TelemetryData;
  expanded?: boolean;
}

/**
 * Compact SVG Artificial Horizon (pitch/roll) + critical Mission Planner readouts
 * rendered as a translucent tactical HUD overlay on the minimap.
 */
export function AttitudeHud({ tlm, expanded = false }: AttitudeHudProps) {
  const roll = Number.isFinite(tlm.roll ?? NaN) ? (tlm.roll as number) : 0;
  const pitch = Number.isFinite(tlm.pitch ?? NaN) ? (tlm.pitch as number) : 0;
  const size = expanded ? 92 : 66;
  const pitchPx = Math.max(-24, Math.min(24, pitch * 1.1));

  return (
    <div
      className={`pointer-events-none flex items-end gap-2 bg-[#0a0f16]/82 backdrop-blur-sm border border-slate-700/70 rounded-lg shadow-xl ${
        expanded ? 'p-2.5' : 'p-1.5'
      }`}
    >
      {/* Artificial Horizon */}
      <div className="shrink-0 relative" style={{ width: size, height: size }}>
        <svg viewBox="-50 -50 100 100" className="w-full h-full rounded-full border border-slate-600/80 overflow-hidden">
          <defs>
            <clipPath id={`hud-clip-${expanded ? 'lg' : 'sm'}`}>
              <circle cx="0" cy="0" r="49" />
            </clipPath>
          </defs>
          <g clipPath={`url(#hud-clip-${expanded ? 'lg' : 'sm'})`}>
            <g transform={`rotate(${-roll}) translate(0, ${pitchPx})`}>
              {/* Sky */}
              <rect x="-120" y="-120" width="240" height="120" fill="#1e3a5f" />
              {/* Ground */}
              <rect x="-120" y="0" width="240" height="120" fill="#4b3621" />
              {/* Horizon line */}
              <line x1="-120" y1="0" x2="120" y2="0" stroke="#e2e8f0" strokeWidth="1.5" />
              {/* Pitch ladder */}
              {[-20, -10, 10, 20].map((deg) => (
                <line
                  key={deg}
                  x1={Math.abs(deg) === 10 ? -10 : -15}
                  x2={Math.abs(deg) === 10 ? 10 : 15}
                  y1={-deg * 1.1}
                  y2={-deg * 1.1}
                  stroke="rgba(226,232,240,0.65)"
                  strokeWidth="1"
                />
              ))}
            </g>
          </g>
          {/* Fixed aircraft wings */}
          <path d="M -22 0 L -8 0 L -4 4 M 22 0 L 8 0 L 4 4" fill="none" stroke="#facc15" strokeWidth="2.4" strokeLinecap="round" />
          <circle cx="0" cy="0" r="1.8" fill="#facc15" />
          {/* Bank ticks */}
          <line x1="0" y1="-48" x2="0" y2="-43" stroke="#38bdf8" strokeWidth="1.8" />
        </svg>
        <div className="absolute bottom-0.5 inset-x-0 text-center text-[8px] font-bold text-slate-200 tabular-nums drop-shadow">
          {tlm.yaw !== null && tlm.yaw !== undefined ? `${Math.round(tlm.yaw)}°` : '---'}
        </div>
      </div>

      {/* Mission Planner numeric grid */}
      <div className={`grid ${expanded ? 'grid-cols-3 gap-x-3.5 gap-y-1.5 text-[11px]' : 'grid-cols-2 gap-x-2.5 gap-y-0.5 text-[10px]'} tabular-nums`}>
        <HudStat label="ALT" value={tlm.alt != null ? `${fmtNum(tlm.alt, 1)}m` : '--'} accent="text-sky-300" />
        <HudStat label="SPD" value={tlm.groundspeed != null ? `${fmtNum(tlm.groundspeed, 1)}m/s` : '--'} />
        <HudStat label="PITCH" value={tlm.pitch != null ? `${fmtSigned(tlm.pitch, 1)}°` : '--'} />
        <HudStat label="ROLL" value={tlm.roll != null ? `${fmtSigned(tlm.roll, 1)}°` : '--'} />
        <HudStat label="VS" value={tlm.vspeed != null ? `${fmtSigned(tlm.vspeed, 1)}` : '--'} />
        <HudStat label="HOME" value={tlm.dist_mav != null ? `${fmtNum(tlm.dist_mav, 0)}m` : '--'} />
        {expanded && (
          <>
            <HudStat label="WP" value={tlm.dist_wp != null ? `${fmtNum(tlm.dist_wp, 1)}m` : '--'} />
            <HudStat label="THR" value={tlm.throttle != null ? `${tlm.throttle}%` : '--'} />
            <HudStat label="MSL" value={tlm.alt_msl != null ? `${fmtNum(tlm.alt_msl, 0)}m` : '--'} />
          </>
        )}
      </div>
    </div>
  );
}

function HudStat({ label, value, accent = 'text-slate-100' }: { label: string; value: string; accent?: string }) {
  return (
    <div className="flex items-baseline justify-between gap-1.5 leading-tight">
      <span className="text-[9px] text-slate-400 font-semibold tracking-wider">{label}</span>
      <span className={`font-mono font-bold ${accent}`}>{value}</span>
    </div>
  );
}
