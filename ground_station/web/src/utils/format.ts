import type { CamServoConfig, FlagSpecItem, FlagValues } from '../types';

export function buildDefaultFlags(spec: FlagSpecItem[]): FlagValues {
  const out: FlagValues = {};
  for (const item of spec) {
    if (item.defaultEnabled && item.defaultValue !== '') {
      out[item.flag] = item.kind === 'bool' ? true : item.defaultValue;
    }
  }
  return out;
}

export function buildFlagArgs(spec: FlagSpecItem[], values: FlagValues): string[] {
  const out: string[] = [];
  for (const item of spec) {
    if (!(item.flag in values)) continue;
    const raw = values[item.flag];
    if (raw === undefined || raw === null) continue;
    if (item.kind === 'bool') {
      const s = String(raw).trim().toLowerCase();
      if (raw && s !== '0' && s !== 'false' && s !== 'no' && s !== '') {
        out.push(item.flag);
      }
      continue;
    }
    const text = String(raw).trim();
    if (!text) continue;
    if (item.kind === 'int') {
      const n = Number(text);
      if (!Number.isInteger(n)) throw new Error(`${item.flag} must be an integer`);
      out.push(item.flag, String(n));
    } else if (item.kind === 'float') {
      const n = Number(text);
      if (!Number.isFinite(n)) throw new Error(`${item.flag} must be a number`);
      out.push(item.flag, String(n));
    } else {
      out.push(item.flag, text);
    }
  }
  return out;
}

export function safeBuildPreview(script: string, spec: FlagSpecItem[], values: FlagValues): string {
  try {
    const args = buildFlagArgs(spec, values);
    return args.length ? `${script} ${args.join(' ')}` : script;
  } catch (err) {
    return `${script} <invalid: ${err instanceof Error ? err.message : String(err)}>`;
  }
}

export function cameraAngleToPwm(angleDeg: number, cfg?: CamServoConfig): number {
  const pwm0 = cfg?.pwm_0deg ?? 900;
  const pwm90 = cfg?.pwm_90deg ?? 1880;
  if (!Number.isFinite(angleDeg) || angleDeg < -90 || angleDeg > 90) {
    throw new Error('Angle must be between -90° and 90°');
  }
  return Math.round(pwm0 + (Math.abs(angleDeg) / 90.0) * (pwm90 - pwm0));
}

export function visionCardTitle(scriptName: string): string {
  if (scriptName === 'pi_delivery_vision.py') return 'Delivery Vision';
  if (scriptName === 'pi_scout_pixhawk_direct.py') return 'Direct Scout Vision';
  return 'Vision Detection';
}

export function visionLogTitle(scriptName: string): string {
  if (scriptName === 'pi_delivery_vision.py') return 'Delivery Vision';
  if (scriptName === 'pi_scout_pixhawk_direct.py') return 'Direct Scout Vision';
  return 'Vision Output';
}

export function visionButtonLabels(scriptName: string): [string, string] {
  if (scriptName === 'pi_delivery_vision.py') return ['Start Delivery Vision', 'Stop Delivery Vision'];
  return ['Start Vision', 'Stop Vision'];
}

export function missionCardTitle(scriptName: string): string {
  if (scriptName === 'scout_sweep.py') return 'Scout Sweep';
  if (scriptName === 'payload_delivery.py') return 'Payload Delivery';
  return 'Mission Script';
}

export function missionLogTitle(scriptName: string): string {
  if (scriptName === 'scout_sweep.py') return 'Scout Sweep Output';
  if (scriptName === 'payload_delivery.py') return 'Delivery Output';
  return 'Mission Output';
}

export function missionButtonLabels(scriptName: string): [string, string] {
  if (scriptName === 'scout_sweep.py') return ['Start Scout Sweep', 'Stop Scout Sweep'];
  if (scriptName === 'payload_delivery.py') return ['Start Delivery', 'Stop Delivery'];
  return ['Start Mission', 'Stop Mission'];
}

export function fmtNum(val: number | null | undefined, digits = 1, fallback = '--'): string {
  if (val === null || val === undefined || !Number.isFinite(val)) return fallback;
  return val.toFixed(digits);
}

export function fmtSigned(val: number | null | undefined, digits = 1): string {
  if (val === null || val === undefined || !Number.isFinite(val)) return '--';
  return `${val >= 0 ? '+' : ''}${val.toFixed(digits)}`;
}

export function nowTimeStr(): string {
  const d = new Date();
  return d.toTimeString().slice(0, 8);
}

export function nowMpTimestamp(): string {
  const d = new Date();
  const pad = (n: number) => String(n).padStart(2, '0');
  return `${pad(d.getDate())}-${pad(d.getMonth() + 1)}-${d.getFullYear()} ${pad(d.getHours())}:${pad(d.getMinutes())}:${pad(d.getSeconds())}`;
}

export function formatBytes(n: number): string {
  if (n < 1024) return `${n} B`;
  if (n < 1024 * 1024) return `${(n / 1024).toFixed(1)} KB`;
  return `${(n / (1024 * 1024)).toFixed(2)} MB`;
}

export function parseVideoRes(label: string): [number, number] {
  const token = label.trim().split(/\s+/)[0] ?? '';
  if (token.includes('x')) {
    const [w, h] = token.split('x');
    const wn = Number(w);
    const hn = Number(h);
    if (Number.isFinite(wn) && Number.isFinite(hn)) return [wn, hn];
  }
  return [0, 0];
}

export function fileToBase64(file: File): Promise<string> {
  return new Promise((resolve, reject) => {
    const reader = new FileReader();
    reader.onload = () => {
      const res = String(reader.result || '');
      const idx = res.indexOf(',');
      resolve(idx >= 0 ? res.slice(idx + 1) : res);
    };
    reader.onerror = () => reject(reader.error ?? new Error('Failed to read file'));
    reader.readAsDataURL(file);
  });
}

export function haversineM(lat1: number, lon1: number, lat2: number, lon2: number): number {
  const R = 6371000;
  const p1 = (lat1 * Math.PI) / 180;
  const p2 = (lat2 * Math.PI) / 180;
  const dp = ((lat2 - lat1) * Math.PI) / 180;
  const dl = ((lon2 - lon1) * Math.PI) / 180;
  const a = Math.sin(dp / 2) ** 2 + Math.cos(p1) * Math.cos(p2) * Math.sin(dl / 2) ** 2;
  return 2 * R * Math.asin(Math.min(1, Math.sqrt(a)));
}

export function bearingDeg(lat1: number, lon1: number, lat2: number, lon2: number): number {
  const p1 = (lat1 * Math.PI) / 180;
  const p2 = (lat2 * Math.PI) / 180;
  const dl = ((lon2 - lon1) * Math.PI) / 180;
  const y = Math.sin(dl) * Math.cos(p2);
  const x = Math.cos(p1) * Math.sin(p2) - Math.sin(p1) * Math.cos(p2) * Math.cos(dl);
  return ((Math.atan2(y, x) * 180) / Math.PI + 360) % 360;
}
