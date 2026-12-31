export type FlagKind = 'str' | 'int' | 'float' | 'bool';

export interface FlagSpecItem {
  flag: string;
  kind: FlagKind;
  defaultEnabled: boolean;
  defaultValue: string;
  help: string;
}

export type FlagValues = Record<string, string | boolean>;

export interface PortInfo {
  device: string;
  description: string;
}

export interface CamServoPreset {
  label: string;
  angle: number;
}

export interface CamServoConfig {
  default_ch: number;
  min_ch: number;
  max_ch: number;
  pwm_0deg: number;
  pwm_90deg: number;
  presets: CamServoPreset[];
}

export interface VideoConfig {
  available: boolean;
  default_source: string;
  default_backend: string;
  backends: string[];
  resolutions: string[];
}

export interface TelemetryData {
  lat?: number | null;
  lon?: number | null;
  home_lat?: number | null;
  home_lon?: number | null;
  alt?: number | null;
  alt_msl?: number | null;
  groundspeed?: number | null;
  airspeed?: number | null;
  dist_wp?: number | null;
  yaw?: number | null;
  pitch?: number | null;
  roll?: number | null;
  heading?: number | null;
  throttle?: number | null;
  vspeed?: number | null;
  dist_mav?: number | null;
  fix_type?: number | null;
  fix_name?: string | null;
  satellites?: number | null;
  hdop?: number | null;
  battery_v?: number | null;
  battery_a?: number | null;
  battery_pct?: number | null;
  mode?: string | null;
  armed?: boolean | null;
}

export interface ProcessStatus {
  running: boolean;
  code: number | null;
  known: boolean;
}

export interface VideoStatus {
  running: boolean;
  text: string;
  level: 'idle' | 'warn' | 'ok' | 'error';
  fps: number;
  width: number;
  height: number;
}

export interface ConnectionConfig {
  port: string;
  baud: number;
  mp_udp_port: number;
  udp_mode: 'udp_push' | 'udp_host';
}

export interface IOStats {
  ser_rx: number;
  ser_tx: number;
  udp_rx: number;
  udp_tx: number;
}

export interface LogRunSummary {
  channel: string;
  run_index: number;
  script: string;
  command: string;
  trigger: string;
  path: string;
  rel_path: string;
  started_at: string;
  ended_at: string | null;
  exit_code: number | null;
  line_count: number;
  active: boolean;
  end_reason: string;
}

export interface LogSessionStatus {
  enabled: boolean;
  session_id: string;
  mode: string;
  session_dir: string;
  base_dir: string;
  started_at: string;
  total_lines: number;
  statustext_lines: number;
  shell_lines: number;
  shell_commands: number;
  active_runs: Record<string, LogRunSummary | null>;
  runs: LogRunSummary[];
  file_count: number;
  files: { rel_path: string; size_bytes: number }[];
}

export interface BridgeSnapshot {
  connected: boolean;
  connection: ConnectionConfig;
  last_fc_hb: number;
  last_pi_hb: number;
  telemetry: TelemetryData;
  scout_status: ProcessStatus;
  mission_status: ProcessStatus;
  survivor_count_pi: number;
  servo_raw: Record<string, number>;
  stats: IOStats;
  note: string;
  video: VideoStatus;
  logs?: LogSessionStatus;
  server_time: number;
}

export interface BootstrapResponse {
  version: string;
  platform: string;
  scout_scripts: string[];
  default_scout_script: string;
  mission_scripts: string[];
  default_mission_script: string;
  scout_flag_specs: Record<string, FlagSpecItem[]>;
  mission_flag_specs: Record<string, FlagSpecItem[]>;
  commands: Record<string, number>;
  targets: {
    BRIDGE: number;
    SCOUT: number;
    MISSION: number;
    SHELL: number;
  };
  cam_servo: CamServoConfig;
  video: VideoConfig;
  ports: PortInfo[];
  kml_files: string[];
  target_files: string[];
  state: BridgeSnapshot;
}

export interface SurvivorEntry {
  id: number;
  lat: number;
  lon: number;
  conf: number;
  time: string;
  send: boolean;
  status: 'Marked' | 'Uploaded' | 'Out of Bounds';
  inCenter?: boolean;
  fromPi?: boolean;
}

export interface KmlPreview {
  kml: string;
  is_grid: boolean;
  is_polygon: boolean;
  boundary: [number, number][];
  waypoints: [number, number][];
  area_m2: number;
  sweep_angle_deg: number;
  spacing_m: number;
  spacing_mode: string;
  total_distance_m: number;
  strip_count: number;
  end_cap_count: number;
  all_waypoints_inside: boolean;
  min_frames_in_view: number;
  footprint: {
    hfov_deg: number;
    mount_pitch_deg: number;
    min_grazing_angle_deg: number;
    d_near_m: number;
    d_far_m: number;
    width_mid_m: number;
  } | null;
}

export interface TileCacheJob {
  running: boolean;
  layer: string;
  region_name: string;
  done: number;
  total: number;
  downloaded: number;
  skipped: number;
  failed: number;
  error: string;
}

export interface TileCacheStats {
  layers: Record<string, { count: number; size_bytes: number; size_mb: number }>;
  total_count: number;
  total_size_mb: number;
  cache_dir: string;
  job: TileCacheJob;
}

export interface TileRegionEstimate {
  total_tiles: number;
  already_cached: number;
  to_download: number;
  est_mb: number;
  capped: boolean;
  max_allowed: number;
}

export type BridgeEvent =
  | { kind: 'snapshot'; data: BridgeSnapshot }
  | { kind: 'connection'; connected: boolean; connection: ConnectionConfig }
  | { kind: 'fc_hb'; ts: number; sysid: number }
  | { kind: 'pi_hb'; ts: number; sysid: number }
  | { kind: 'tlm'; data: TelemetryData }
  | { kind: 'statustext'; text: string }
  | { kind: 'servo_raw'; data: Record<string, number> }
  | {
      kind: 'servo_ack';
      ok: boolean;
      channel: number;
      pwm: number;
      raw: number | null;
      label: string;
      note: string;
    }
  | {
      kind: 'status';
      data: {
        scout_running: boolean;
        scout_code: number | null;
        mission_running: boolean;
        mission_code: number | null;
        survivor_count: number;
      };
    }
  | { kind: 'log'; data: { target: number; line: string } }
  | { kind: 'survivor'; data: { id: number; lat: number; lon: number; conf: number; in_center?: boolean } }
  | { kind: 'ack'; data: { cmd_id: number; ok: boolean; note: string } }
  | { kind: 'stats'; ser_rx: number; ser_tx: number; udp_rx: number; udp_tx: number }
  | { kind: 'kml_done'; ok: boolean; note: string; filename: string }
  | { kind: 'targets_done'; ok: boolean; note: string; count: number; ids: number[] }
  | { kind: 'video_scan'; sources: string[] }
  | { kind: 'video_status'; data: VideoStatus }
  | { kind: 'tile_cache_progress'; data: TileCacheJob }
  | { kind: 'log_status'; data: LogSessionStatus }
  | { kind: 'error' | 'info'; text: string };
