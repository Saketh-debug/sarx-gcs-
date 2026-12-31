import { useCallback, useEffect, useMemo, useRef, useState } from 'react';
import type {
  BootstrapResponse,
  BridgeEvent,
  FlagSpecItem,
  FlagValues,
  IOStats,
  KmlPreview,
  LogSessionStatus,
  PortInfo,
  ProcessStatus,
  SurvivorEntry,
  TelemetryData,
  TileCacheJob,
  VideoStatus,
} from './types';
import { bridgeApi, isTauriRuntime } from './services/bridgeApi';
import { DemoSimulator } from './services/demoSim';
import {
  buildDefaultFlags,
  buildFlagArgs,
  fileToBase64,
  fmtNum,
  fmtSigned,
  nowTimeStr,
} from './utils/format';
import { isPointInBoundaryLatLon } from './utils/geometry';
import { HeaderBar } from './components/HeaderBar';
import { VisionCard, MissionCard } from './components/ScriptCard';
import { FlagEditorModal } from './components/FlagEditorModal';
import { TacticalMap } from './components/TacticalMap';
import { CamServoBar } from './components/CamServoBar';
import { VideoPanel } from './components/VideoPanel';
import { BottomWorkspace, type WorkspaceTab } from './components/BottomWorkspace';
import { SplitHandle } from './components/SplitHandle';

const FALLBACK_SCOUT_SCRIPTS = ['pi_scout_runner.py', 'pi_scout_pixhawk_direct.py', 'pi_delivery_vision.py'];
const FALLBACK_MISSION_SCRIPTS = [
  'saketh.py',
  'saketh_detect_land.py',
  'saketh_servo.py',
  'saketh_person_servo.py',
  'scout_sweep.py',
  'payload_delivery.py',
];

export default function App() {
  const [boot, setBoot] = useState<BootstrapResponse | null>(null);
  const [wsOpen, setWsOpen] = useState(false);
  const [connected, setConnected] = useState(false);
  const [connecting, setConnecting] = useState(false);
  const [demoMode, setDemoMode] = useState(false);

  // Connection form
  const [ports, setPorts] = useState<PortInfo[]>([]);
  const [port, setPort] = useState('');
  const [baud, setBaud] = useState('115200');
  const [mpPort, setMpPort] = useState('14550');
  const [udpMode, setUdpMode] = useState<'udp_push' | 'udp_host'>('udp_push');

  // Heartbeats & telemetry
  const [lastFcHb, setLastFcHb] = useState(0);
  const [lastPiHb, setLastPiHb] = useState(0);
  const [nowSec, setNowSec] = useState(() => Date.now() / 1000);
  const [tlm, setTlm] = useState<TelemetryData>({});
  const [trail, setTrail] = useState<[number, number][]>([]);
  const [stats, setStats] = useState<IOStats>({ ser_rx: 0, ser_tx: 0, udp_rx: 0, udp_tx: 0 });
  const [note, setNote] = useState('Connecting to local SARX bridge...');

  // Process statuses
  const [scoutStatus, setScoutStatus] = useState<ProcessStatus>({ running: false, code: null, known: false });
  const [missionStatus, setMissionStatus] = useState<ProcessStatus>({ running: false, code: null, known: false });

  // Scripts & flag maps (exact defaults loaded from common/remote_cmd_codec.py via bridge)
  const [activeScoutScript, setActiveScoutScript] = useState('pi_scout_runner.py');
  const [activeMissionScript, setActiveMissionScript] = useState('scout_sweep.py');
  const [scoutFlagsByScript, setScoutFlagsByScript] = useState<Record<string, FlagValues>>({});
  const [missionFlagsByScript, setMissionFlagsByScript] = useState<Record<string, FlagValues>>({});
  const [kmlFiles, setKmlFiles] = useState<string[]>([]);
  const [targetFiles, setTargetFiles] = useState<string[]>(['staged_targets.json', 'scout_survivors.json']);
  const [uploadingKml, setUploadingKml] = useState(false);
  const [uploadingTargets, setUploadingTargets] = useState(false);

  // Flag editor modal
  const [flagModal, setFlagModal] = useState<'scout' | 'mission' | null>(null);

  // Logs & tabs
  const [workspaceTab, setWorkspaceTab] = useState<WorkspaceTab>('consoles');
  const [scoutLogs, setScoutLogs] = useState<string[]>([]);
  const [missionLogs, setMissionLogs] = useState<string[]>([]);
  const [messages, setMessages] = useState<string[]>([]);
  const [shellLogs, setShellLogs] = useState<string[]>([]);
  const [logStatus, setLogStatus] = useState<LogSessionStatus | null>(null);

  // Survivors
  const [survivors, setSurvivors] = useState<Record<number, SurvivorEntry>>({});
  const piSurvivorIdsRef = useRef<Set<number>>(new Set());
  const dismissedIdsRef = useRef<Set<number>>(new Set());
  const seenSurvivorIdsRef = useRef<Set<number>>(new Set());
  const lastSyncReqRef = useRef(0);
  const [focusSurvivorId, setFocusSurvivorId] = useState<number | null>(null);

  // Camera servo
  const [servoRaw, setServoRaw] = useState<Record<string, number>>({});
  const [servoStatusText, setServoStatusText] = useState('Disconnected');
  const [servoStatusOk, setServoStatusOk] = useState<boolean | null>(null);

  // Video
  const [videoSources, setVideoSources] = useState<string[]>([]);
  const [videoStatus, setVideoStatus] = useState<VideoStatus>({
    running: false,
    text: 'Stopped',
    level: 'idle',
    fps: 0,
    width: 0,
    height: 0,
  });

  // Minimap
  const [mapExpanded, setMapExpanded] = useState(false);
  const [kmlPreview, setKmlPreview] = useState<KmlPreview | null>(null);
  const [kmlLoading, setKmlLoading] = useState(false);
  const [kmlError, setKmlError] = useState<string | null>(null);
  const [tileJob, setTileJob] = useState<TileCacheJob | null>(null);
  const kmlPreviewRef = useRef<KmlPreview | null>(null);
  kmlPreviewRef.current = kmlPreview;
  const activeBoundaryRef = useRef<{ kml: string; pts: [number, number][] }>({ kml: '', pts: [] });

  // Resizable layout state (persisted to localStorage)
  const mainRef = useRef<HTMLElement>(null);
  const rightColRef = useRef<HTMLElement>(null);
  const cardsRowRef = useRef<HTMLDivElement>(null);
  const [rightPaneWidth, setRightPaneWidth] = useState(() => {
    const saved = Number(localStorage.getItem('sarx.rightPaneWidth'));
    return Number.isFinite(saved) && saved >= 290 && saved <= 900 ? saved : 430;
  });
  const [mapHeightPct, setMapHeightPct] = useState(() => {
    const saved = Number(localStorage.getItem('sarx.mapHeightPct'));
    return Number.isFinite(saved) && saved >= 22 && saved <= 85 ? saved : 58;
  });
  const [visionCardPct, setVisionCardPct] = useState(() => {
    const saved = Number(localStorage.getItem('sarx.visionCardPct'));
    return Number.isFinite(saved) && saved >= 25 && saved <= 75 ? saved : 50;
  });
  const [cardsHeightPx, setCardsHeightPx] = useState(() => {
    const saved = Number(localStorage.getItem('sarx.cardsHeightPx'));
    return Number.isFinite(saved) && saved >= 120 && saved <= 360 ? saved : 0; // 0 = auto fit
  });

  const handleResetLayout = () => {
    setRightPaneWidth(430);
    setMapHeightPct(58);
    setVisionCardPct(50);
    setCardsHeightPx(0);
    localStorage.removeItem('sarx.rightPaneWidth');
    localStorage.removeItem('sarx.mapHeightPct');
    localStorage.removeItem('sarx.visionCardPct');
    localStorage.removeItem('sarx.cardsHeightPx');
    localStorage.removeItem('sarx.consoleSplitPct');
    setNote('Layout reset to defaults');
  };

  // Refs for callbacks
  const activeScoutRef = useRef(activeScoutScript);
  activeScoutRef.current = activeScoutScript;
  const activeMissionRef = useRef(activeMissionScript);
  activeMissionRef.current = activeMissionScript;
  const connectedRef = useRef(connected);
  connectedRef.current = connected;
  const demoRef = useRef<DemoSimulator | null>(null);
  const cmdsRef = useRef<Record<string, number>>({
    START_SCOUT: 1,
    STOP_SCOUT: 2,
    START_MISSION: 3,
    STOP_MISSION: 4,
    GET_STATUS: 5,
    SYNC_SURVIVORS: 8,
    SHELL_CANCEL: 11,
  });

  // Heartbeat freshness ticker
  useEffect(() => {
    const id = window.setInterval(() => setNowSec(Date.now() / 1000), 1000);
    return () => window.clearInterval(id);
  }, []);

  const upsertSurvivor = useCallback(
    (sid: number, lat: number, lon: number, conf: number, fromPi: boolean): boolean => {
      if (fromPi && dismissedIdsRef.current.has(sid)) return false;
      if (fromPi) {
        const { kml: bKml, pts: bPts } = activeBoundaryRef.current;
        if (bPts.length >= 3 && !isPointInBoundaryLatLon(lat, lon, bPts)) {
          dismissedIdsRef.current.add(sid);
          const msg = `[OUT OF BOUNDS] Ignored Survivor #${String(sid).padStart(2, '0')} (${lat.toFixed(7)}, ${lon.toFixed(7)}) — outside ${bKml}`;
          setScoutLogs((prev) => [...prev.slice(-499), msg]);
          setNote(msg);
          return false;
        }
        piSurvivorIdsRef.current.add(sid);
      }
      setSurvivors((prev) => {
        const existing = prev[sid];
        if (!existing) {
          return {
            ...prev,
            [sid]: {
              id: sid,
              lat,
              lon,
              conf,
              time: nowTimeStr(),
              send: true,
              status: 'Marked',
              fromPi,
            },
          };
        }
        return {
          ...prev,
          [sid]: {
            ...existing,
            lat,
            lon,
            conf: Math.max(existing.conf, conf),
          },
        };
      });
      return true;
    },
    []
  );

  const handleEvent = useCallback(
    (ev: BridgeEvent) => {
      switch (ev.kind) {
        case 'snapshot': {
          const s = ev.data;
          setConnected(s.connected);
          setLastFcHb(s.last_fc_hb);
          setLastPiHb(s.last_pi_hb);
          setTlm(s.telemetry || {});
          setScoutStatus(s.scout_status);
          setMissionStatus(s.mission_status);
          setServoRaw(s.servo_raw || {});
          setStats(s.stats);
          setVideoStatus(s.video);
          if (s.logs) setLogStatus(s.logs);
          if (s.note) setNote(s.note);
          break;
        }
        case 'connection':
          setConnected(ev.connected);
          if (!ev.connected) {
            setLastFcHb(0);
            setLastPiHb(0);
            setServoStatusText('Disconnected');
            setServoStatusOk(null);
          } else {
            setServoStatusText('Ready');
            setServoStatusOk(null);
          }
          break;
        case 'fc_hb':
          setLastFcHb(ev.ts);
          break;
        case 'pi_hb':
          setLastPiHb(ev.ts);
          break;
        case 'tlm': {
          const d = ev.data;
          setTlm(d);
          if (d.lat != null && d.lon != null) {
            setTrail((prev) => {
              const last = prev[prev.length - 1];
              if (last && Math.abs(last[0] - d.lat!) < 0.000003 && Math.abs(last[1] - d.lon!) < 0.000003) {
                return prev;
              }
              const next: [number, number][] = [...prev, [d.lat!, d.lon!]];
              return next.length > 600 ? next.slice(-600) : next;
            });
          }
          break;
        }
        case 'statustext':
          setMessages((prev) => [ev.text, ...prev.slice(0, 299)]);
          break;
        case 'servo_raw':
          setServoRaw(ev.data);
          break;
        case 'servo_ack':
          setServoStatusText(ev.note);
          setServoStatusOk(ev.ok);
          setNote(`[Cam Servo] ${ev.note}`);
          if (ev.raw != null) {
            setServoRaw((prev) => ({ ...prev, [String(ev.channel)]: ev.raw! }));
          }
          break;
        case 'status': {
          const st = ev.data;
          setScoutStatus({ running: st.scout_running, code: st.scout_code, known: true });
          setMissionStatus({ running: st.mission_running, code: st.mission_code, known: true });
          // Auto gap-recovery sync (same rule as ground_launcher.py)
          if (
            connectedRef.current &&
            activeScoutRef.current !== 'pi_delivery_vision.py'
          ) {
            const knownCount = new Set([...piSurvivorIdsRef.current, ...dismissedIdsRef.current]).size;
            const now = Date.now() / 1000;
            if (st.survivor_count > knownCount && now - lastSyncReqRef.current > 2.5) {
              lastSyncReqRef.current = now;
              const maxId = Math.max(0, ...piSurvivorIdsRef.current, ...dismissedIdsRef.current);
              bridgeApi.sendCommand(cmdsRef.current.SYNC_SURVIVORS, undefined, 0, String(maxId)).catch(() => {});
            }
          }
          break;
        }
        case 'log': {
          const { target, line } = ev.data;
          if (target === 1) {
            setScoutLogs((prev) => [...prev.slice(-499), line]);
          } else if (target === 3) {
            setShellLogs((prev) => [...prev.slice(-499), line]);
          } else {
            setMissionLogs((prev) => [...prev.slice(-499), line]);
          }
          break;
        }
        case 'survivor': {
          const d = ev.data;
          const added = upsertSurvivor(d.id, d.lat, d.lon, d.conf ?? 0, true);
          if (added && !seenSurvivorIdsRef.current.has(d.id)) {
            seenSurvivorIdsRef.current.add(d.id);
            const line = `[SURVIVOR #${String(d.id).padStart(2, '0')}] lat=${d.lat.toFixed(7)}, lon=${d.lon.toFixed(7)} (conf=${(d.conf ?? 0).toFixed(2)})`;
            setScoutLogs((prev) => [...prev.slice(-499), line]);
            setNote(`[Survivor #${d.id}] ${d.lat.toFixed(6)}, ${d.lon.toFixed(6)} → added to map & table`);
          }
          break;
        }
        case 'ack': {
          const { ok, note: ackNote, cmd_id } = ev.data;
          const line = `[Bridge ${ok ? 'OK' : 'ERR'}] ${ackNote}`;
          setNote(line);
          if (!ok && ackNote) {
            if (cmd_id === 1 || cmd_id === 2) setScoutLogs((prev) => [...prev.slice(-499), line]);
            else if (cmd_id === 3 || cmd_id === 4) setMissionLogs((prev) => [...prev.slice(-499), line]);
            else if (cmd_id === 10 || cmd_id === 11) setShellLogs((prev) => [...prev.slice(-499), line]);
          }
          break;
        }
        case 'stats':
          setStats({
            ser_rx: ev.ser_rx,
            ser_tx: ev.ser_tx,
            udp_rx: ev.udp_rx,
            udp_tx: ev.udp_tx,
          });
          break;
        case 'kml_done': {
          setUploadingKml(false);
          if (ev.ok) {
            const currentMission = activeMissionRef.current;
            setKmlFiles((prev) => Array.from(new Set([...prev, ev.filename])).sort());
            setMissionFlagsByScript((prev) => ({
              ...prev,
              [currentMission]: { ...(prev[currentMission] ?? {}), '--kml': ev.filename },
            }));
            setNote(`[KML OK] ${ev.note}`);
          } else {
            setNote(`[KML ERR] ${ev.note}`);
          }
          break;
        }
        case 'targets_done':
          setUploadingTargets(false);
          if (ev.ok) {
            const idSet = new Set(ev.ids);
            setSurvivors((prev) => {
              const next = { ...prev };
              idSet.forEach((id) => {
                if (next[id]) next[id] = { ...next[id], status: 'Uploaded' };
              });
              return next;
            });
            setMissionFlagsByScript((prev) => ({
              ...prev,
              'payload_delivery.py': {
                ...(prev['payload_delivery.py'] ?? {}),
                '--targets': 'staged_targets.json',
              },
            }));
            setNote(`[Targets OK] ${ev.note}`);
          } else {
            setNote(`[Targets ERR] ${ev.note}`);
          }
          break;
        case 'video_scan':
          setVideoSources(ev.sources);
          if (ev.sources.length) {
            setNote(`[Video] Found ${ev.sources.length} camera source(s)`);
          } else {
            setNote('[Video] No USB cameras found');
          }
          break;
        case 'video_status':
          setVideoStatus(ev.data);
          break;
        case 'tile_cache_progress':
          setTileJob(ev.data);
          break;
        case 'log_status':
          setLogStatus(ev.data);
          break;
        case 'error':
        case 'info':
          setNote(ev.text);
          break;
      }
    },
    [upsertSurvivor]
  );

  // Bootstrap from bridge_server.py + connect WS
  useEffect(() => {
    let mounted = true;
    bridgeApi
      .bootstrap()
      .then((data) => {
        if (!mounted) return;
        setBoot(data);
        cmdsRef.current = data.commands;
        setPorts(data.ports);
        if (data.ports.length > 0 && !port) {
          setPort(data.ports[0].device);
        }
        setKmlFiles(data.kml_files);
        setTargetFiles(data.target_files);
        setActiveScoutScript(data.default_scout_script);
        setActiveMissionScript(data.default_mission_script);
        if (data.state.logs) setLogStatus(data.state.logs);

        const sDefaults: Record<string, FlagValues> = {};
        for (const s of data.scout_scripts) {
          sDefaults[s] = buildDefaultFlags(data.scout_flag_specs[s] || []);
        }
        const mDefaults: Record<string, FlagValues> = {};
        for (const m of data.mission_scripts) {
          mDefaults[m] = buildDefaultFlags(data.mission_flag_specs[m] || []);
        }
        setScoutFlagsByScript(sDefaults);
        setMissionFlagsByScript(mDefaults);

        if (data.state.connected) {
          setConnected(true);
          setPort(data.state.connection.port);
          setBaud(String(data.state.connection.baud));
          setMpPort(String(data.state.connection.mp_udp_port));
          setUdpMode(data.state.connection.udp_mode);
          setServoStatusText('Ready');
        }
        setNote('Ready — select COM port and Connect (or enable Demo to preview map)');
      })
      .catch((err) => {
        if (!mounted) return;
        setNote(`Bridge offline: ${err instanceof Error ? err.message : String(err)} — run ground_station\\bridge_server.py`);
      });

    const disconnectWs = bridgeApi.connectEvents(handleEvent, (open) => {
      if (mounted) setWsOpen(open);
    });

    return () => {
      mounted = false;
      disconnectWs();
    };
  }, [handleEvent]);

  // Derived specs & flags
  const scoutScripts = boot?.scout_scripts ?? FALLBACK_SCOUT_SCRIPTS;
  const missionScripts = boot?.mission_scripts ?? FALLBACK_MISSION_SCRIPTS;
  const scoutSpec: FlagSpecItem[] = boot?.scout_flag_specs[activeScoutScript] ?? [];
  const missionSpec: FlagSpecItem[] = boot?.mission_flag_specs[activeMissionScript] ?? [];
  const scoutFlags = scoutFlagsByScript[activeScoutScript] ?? {};
  const missionFlags = missionFlagsByScript[activeMissionScript] ?? {};

  const isScoutSweepSelected = activeMissionScript === 'scout_sweep.py';
  const isScoutSweepRunning = isScoutSweepSelected && missionStatus.running;
  const activeKml = String(missionFlags['--kml'] ?? '').trim();
  const explicitBoundaryKml = String(
    (missionFlagsByScript['payload_delivery.py'] ?? {})['--boundary-kml'] ?? ''
  ).trim();
  const sweepBoundaryKml = String(
    (missionFlagsByScript['scout_sweep.py'] ?? {})['--kml'] ?? ''
  ).trim();
  const activeBoundaryKml = explicitBoundaryKml || sweepBoundaryKml || activeKml;

  // Keep the active boundary polygon loaded across script switches (e.g. scout_sweep -> payload_delivery)
  useEffect(() => {
    if (!activeBoundaryKml || !wsOpen) {
      activeBoundaryRef.current = { kml: '', pts: [] };
      return;
    }
    if (kmlPreview && kmlPreview.kml === activeBoundaryKml && kmlPreview.boundary.length >= 3) {
      activeBoundaryRef.current = { kml: activeBoundaryKml, pts: kmlPreview.boundary };
      return;
    }
    let cancelled = false;
    bridgeApi
      .previewKml({ kml: activeBoundaryKml, flags: { '--raw-waypoints': true } })
      .then((res) => {
        if (!cancelled) {
          activeBoundaryRef.current = {
            kml: res.kml,
            pts: res.boundary.length >= 3 ? res.boundary : [],
          };
        }
      })
      .catch(() => {
        if (!cancelled) {
          activeBoundaryRef.current = { kml: activeBoundaryKml, pts: [] };
        }
      });
    return () => {
      cancelled = true;
    };
  }, [activeBoundaryKml, kmlPreview, wsOpen]);

  // Fetch KML boundary & planned waypoints whenever Scout Sweep is selected or its planning flags change
  const kmlPlanKey = useMemo(() => {
    if (!isScoutSweepSelected || !activeKml) return '';
    return JSON.stringify({
      kml: activeKml,
      alt: missionFlags['--alt'],
      planGrid: missionFlags['--plan-grid'],
      rawWp: missionFlags['--raw-waypoints'],
      spacing: missionFlags['--sweep-spacing'],
      hfov: missionFlags['--hfov'],
      tilt: missionFlags['--tilt'],
      overlap: missionFlags['--overlap'],
      angle: missionFlags['--sweep-angle'],
      edgeMargin: missionFlags['--edge-margin'],
      spacingMode: missionFlags['--spacing-mode'],
      noEndCaps: missionFlags['--no-end-caps'],
      speed: missionFlags['--speed'],
    });
  }, [isScoutSweepSelected, activeKml, missionFlags]);

  useEffect(() => {
    if (!isScoutSweepSelected || !activeKml || !wsOpen) {
      if (!isScoutSweepSelected) {
        setKmlPreview(null);
        setKmlError(null);
      }
      return;
    }
    const timer = window.setTimeout(() => {
      setKmlLoading(true);
      setKmlError(null);
      bridgeApi
        .previewKml({
          kml: activeKml,
          flags: missionFlags,
          home_lat: tlm.home_lat ?? null,
          home_lon: tlm.home_lon ?? null,
        })
        .then((res) => {
          setKmlPreview(res);
          setKmlLoading(false);
        })
        .catch((err) => {
          setKmlPreview(null);
          setKmlError(err instanceof Error ? err.message : String(err));
          setKmlLoading(false);
        });
    }, 280);
    return () => window.clearTimeout(timer);
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [kmlPlanKey, wsOpen]);

  // Mission script switching preserving KML/delay/dry-run (exact ground_launcher.py rule)
  const handleMissionScriptChange = (nextScript: string) => {
    const prevScript = activeMissionScript;
    const prevSpecFlags = new Set((boot?.mission_flag_specs[prevScript] ?? []).map((s) => s.flag));
    const nextSpecFlags = new Set((boot?.mission_flag_specs[nextScript] ?? []).map((s) => s.flag));
    const prevFlags = missionFlagsByScript[prevScript] ?? {};

    setMissionFlagsByScript((all) => {
      const nextFlags: FlagValues = {
        ...(all[nextScript] ?? buildDefaultFlags(boot?.mission_flag_specs[nextScript] ?? [])),
      };
      if (
        prevSpecFlags.has('--kml') &&
        nextSpecFlags.has('--kml') &&
        prevScript !== 'payload_delivery.py' &&
        nextScript !== 'payload_delivery.py'
      ) {
        if (prevFlags['--kml']) nextFlags['--kml'] = prevFlags['--kml'];
      }
      if (prevSpecFlags.has('--delay') && nextSpecFlags.has('--delay')) {
        if (prevFlags['--delay'] !== undefined && prevFlags['--delay'] !== '') {
          nextFlags['--delay'] = prevFlags['--delay'];
        }
      }
      if (prevSpecFlags.has('--dry-run') && nextSpecFlags.has('--dry-run')) {
        if (prevFlags['--dry-run']) nextFlags['--dry-run'] = true;
        else delete nextFlags['--dry-run'];
      }
      return { ...all, [nextScript]: nextFlags };
    });
    setActiveMissionScript(nextScript);
  };

  const applyQuickScoutChange = (patch: FlagValues) => {
    setScoutFlagsByScript((prev) => {
      const next: FlagValues = { ...(prev[activeScoutScript] ?? {}) };
      for (const [k, v] of Object.entries(patch)) {
        if (v === false || v === '') delete next[k];
        else next[k] = v;
      }
      return { ...prev, [activeScoutScript]: next };
    });
  };

  const applyQuickMissionChange = (patch: FlagValues) => {
    setMissionFlagsByScript((prev) => {
      const next: FlagValues = { ...(prev[activeMissionScript] ?? {}) };
      for (const [k, v] of Object.entries(patch)) {
        if (v === false || v === '') delete next[k];
        else next[k] = v;
      }
      return { ...prev, [activeMissionScript]: next };
    });
  };

  // Connection handlers
  const handleRefreshPorts = async () => {
    try {
      const res = await bridgeApi.listPorts();
      setPorts(res.ports);
      if (res.ports.length && !res.ports.some((p) => p.device === port)) {
        setPort(res.ports[0].device);
      }
    } catch (err) {
      setNote(`Port refresh failed: ${err instanceof Error ? err.message : String(err)}`);
    }
  };

  const handleToggleConnect = async () => {
    if (connected) {
      setConnecting(true);
      try {
        await bridgeApi.disconnect();
      } finally {
        setConnecting(false);
      }
      return;
    }
    if (demoMode) {
      demoRef.current?.stop();
      setDemoMode(false);
    }
    if (!port) {
      setNote('[GROUND] Select a COM port first.');
      return;
    }
    setConnecting(true);
    try {
      await bridgeApi.connect({
        port,
        baud: Number(baud) || 115200,
        mp_udp_port: Number(mpPort) || 0,
        udp_mode: udpMode,
      });
    } catch (err) {
      setNote(`[GROUND] Failed to open ${port}: ${err instanceof Error ? err.message : String(err)}`);
    } finally {
      setConnecting(false);
    }
  };

  const handleToggleDemo = () => {
    if (demoMode) {
      demoRef.current?.stop();
      setDemoMode(false);
      setTlm({});
      setLastFcHb(0);
      setLastPiHb(0);
      setNote('Demo simulation stopped');
      return;
    }
    if (!demoRef.current) {
      demoRef.current = new DemoSimulator(handleEvent, () => kmlPreviewRef.current);
    }
    setDemoMode(true);
    setTrail([]);
    demoRef.current.start();
    setNote('[DEMO] Offline simulation active — press Start Scout Sweep to see live waypoints & drone');
  };

  // Script Start / Stop
  const controlsEnabled = connected || demoMode;

  const handleStartScout = () => {
    try {
      buildFlagArgs(scoutSpec, scoutFlags);
    } catch (err) {
      setNote(`[${activeScoutScript}] Invalid flag: ${err instanceof Error ? err.message : String(err)}`);
      return;
    }
    if (demoMode) {
      demoRef.current?.setScoutRunning(true);
      return;
    }
    if (activeScoutScript !== 'pi_delivery_vision.py') {
      seenSurvivorIdsRef.current.clear();
    }
    const payload: Record<string, unknown> = { ...scoutFlags };
    if (activeScoutScript !== (boot?.default_scout_script ?? 'pi_scout_runner.py')) {
      payload.script = activeScoutScript;
    }
    setNote(`Sending START_SCOUT (${activeScoutScript})...`);
    bridgeApi.sendCommand(cmdsRef.current.START_SCOUT, payload).catch((err) => setNote(String(err)));
  };

  const handleStopScout = () => {
    if (demoMode) {
      demoRef.current?.setScoutRunning(false);
      return;
    }
    setNote('Sending STOP_SCOUT...');
    bridgeApi.sendCommand(cmdsRef.current.STOP_SCOUT).catch((err) => setNote(String(err)));
  };

  const handleStartMission = () => {
    try {
      buildFlagArgs(missionSpec, missionFlags);
    } catch (err) {
      setNote(`[${activeMissionScript}] Invalid flag: ${err instanceof Error ? err.message : String(err)}`);
      return;
    }
    if (activeMissionScript === 'payload_delivery.py') {
      if (!missionFlags['--targets'] && !missionFlags['--kml']) {
        setNote('[payload_delivery.py] --targets (or --kml) is required.');
        return;
      }
    } else if (!missionFlags['--kml']) {
      setNote(`[${activeMissionScript}] --kml is required.`);
      return;
    }
    if (demoMode) {
      demoRef.current?.setMissionRunning(true);
      return;
    }
    const payload: Record<string, unknown> = { ...missionFlags, script: activeMissionScript };
    if (
      activeMissionScript === 'payload_delivery.py' &&
      !String(payload['--boundary-kml'] ?? '').trim() &&
      activeBoundaryRef.current.pts.length >= 3 &&
      activeBoundaryRef.current.kml
    ) {
      payload['--boundary-kml'] = activeBoundaryRef.current.kml;
    }
    setNote(`Sending START_MISSION (${activeMissionScript})...`);
    bridgeApi.sendCommand(cmdsRef.current.START_MISSION, payload).catch((err) => setNote(String(err)));
  };

  const handleStopMission = () => {
    if (demoMode) {
      demoRef.current?.setMissionRunning(false);
      return;
    }
    setNote('Sending STOP_MISSION...');
    bridgeApi.sendCommand(cmdsRef.current.STOP_MISSION).catch((err) => setNote(String(err)));
  };

  const handleUploadKmlFile = async (file: File) => {
    setUploadingKml(true);
    try {
      const b64 = await fileToBase64(file);
      const res = await bridgeApi.uploadKml(file.name, b64);
      setKmlFiles((prev) => Array.from(new Set([...prev, res.filename])).sort());
      applyQuickMissionChange({ '--kml': res.filename });
      if (!res.uploaded_to_pi) {
        setUploadingKml(false);
        setNote(`[KML] Loaded ${res.filename} locally for map preview (connect to upload to Pi)`);
      } else {
        setNote(`[KML] Uploading ${res.filename} to Pi...`);
      }
    } catch (err) {
      setUploadingKml(false);
      setNote(`[KML ERR] ${err instanceof Error ? err.message : String(err)}`);
    }
  };

  // Survivors management
  const survivorList = useMemo(
    () => Object.values(survivors).sort((a, b) => a.id - b.id),
    [survivors]
  );

  const handleToggleSurvivor = useCallback((id: number) => {
    setSurvivors((prev) =>
      prev[id] ? { ...prev, [id]: { ...prev[id], send: !prev[id].send } } : prev
    );
  }, []);

  const handleRemoveSurvivor = useCallback((id: number) => {
    setSurvivors((prev) => {
      const next = { ...prev };
      delete next[id];
      return next;
    });
    if (piSurvivorIdsRef.current.has(id)) dismissedIdsRef.current.add(id);
  }, []);

  const handleSetAllSurvivorsSend = (send: boolean) => {
    setSurvivors((prev) => {
      const next: Record<number, SurvivorEntry> = {};
      for (const [k, v] of Object.entries(prev)) {
        next[Number(k)] = { ...v, send };
      }
      return next;
    });
  };

  const handleAddManualSurvivor = (lat: number, lon: number) => {
    const existingIds = [...Object.keys(survivors).map(Number), ...dismissedIdsRef.current];
    const nextId = existingIds.length ? Math.max(...existingIds) + 1 : 1;
    upsertSurvivor(nextId, lat, lon, 1.0, false);
    setNote(`[Targets] Added manual survivor #${nextId}`);
  };

  const handleClearSurvivors = () => {
    setSurvivors({});
    piSurvivorIdsRef.current.clear();
    dismissedIdsRef.current.clear();
    seenSurvivorIdsRef.current.clear();
  };

  const handleSyncSurvivors = () => {
    if (!connected) return;
    lastSyncReqRef.current = Date.now() / 1000;
    const maxId = Math.max(0, ...piSurvivorIdsRef.current, ...dismissedIdsRef.current);
    setNote(`Syncing survivors > ${maxId} from Pi...`);
    bridgeApi.sendCommand(cmdsRef.current.SYNC_SURVIVORS, undefined, 0, String(maxId)).catch((err) => setNote(String(err)));
  };

  const handleUploadTargets = async () => {
    let targets = survivorList
      .filter((s) => s.send)
      .map((s) => ({ id: s.id, lat: s.lat, lon: s.lon }));
    if (!targets.length) {
      setNote('[Targets] No rows marked Send=Yes.');
      return;
    }
    const { kml: bKml, pts: bPts } = activeBoundaryRef.current;
    if (bPts.length >= 3) {
      const kept: typeof targets = [];
      const dropped: typeof targets = [];
      for (const t of targets) {
        if (isPointInBoundaryLatLon(t.lat, t.lon, bPts)) kept.push(t);
        else dropped.push(t);
      }
      if (dropped.length) {
        const droppedSet = new Set(dropped.map((d) => d.id));
        const dropIds = dropped.map((d) => `#${d.id}`).join(', ');
        setSurvivors((prev) => {
          const next = { ...prev };
          droppedSet.forEach((id) => {
            if (next[id]) next[id] = { ...next[id], send: false, status: 'Out of Bounds' };
          });
          return next;
        });
        setMissionLogs((prev) => [
          ...prev.slice(-499),
          `[OUT OF BOUNDS] Dropped ${dropped.length} target(s) (${dropIds}) outside ${bKml}`,
        ]);
      }
      targets = kept;
      if (!targets.length) {
        setNote(`[OUT OF BOUNDS] All selected targets lie outside ${bKml}; upload aborted.`);
        return;
      }
    }
    setUploadingTargets(true);
    try {
      const res = await bridgeApi.uploadTargets(targets, bKml || undefined);
      const extra =
        res.dropped_ids && res.dropped_ids.length
          ? ` (dropped ${res.dropped_ids.length} outside ${bKml})`
          : '';
      setNote(`Uploading ${res.count} target(s) → staged_targets.json...${extra}`);
    } catch (err) {
      setUploadingTargets(false);
      setNote(`[Targets ERR] ${err instanceof Error ? err.message : String(err)}`);
    }
  };

  const handleExportSurvivors = () => {
    if (!survivorList.length) {
      setNote('[Targets] No survivors to export.');
      return;
    }
    const header = 'id,lat,lon,conf,time,send,status';
    const rows = survivorList.map(
      (s) => `${s.id},${s.lat.toFixed(7)},${s.lon.toFixed(7)},${s.conf},${s.time},${s.send ? 1 : 0},${s.status}`
    );
    const blob = new Blob([[header, ...rows].join('\n')], { type: 'text/csv;charset=utf-8' });
    const a = document.createElement('a');
    a.href = URL.createObjectURL(blob);
    a.download = `survivors_${new Date().toISOString().slice(0, 19).replace(/[:T]/g, '-')}.csv`;
    a.click();
    URL.revokeObjectURL(a.href);
  };

  const handleImportSurvivorsFile = async (file: File) => {
    try {
      const text = await file.text();
      if (file.name.toLowerCase().endsWith('.json')) {
        const raw = JSON.parse(text);
        const items = Array.isArray(raw) ? raw : raw.survivors || raw.targets || [];
        items.forEach((it: Record<string, unknown>, idx: number) => {
          const sid = Number(it.id ?? it.survivor_id ?? idx + 1);
          const lat = Number(it.lat ?? it.latitude);
          const lon = Number(it.lon ?? it.longitude);
          const conf = Number(it.conf ?? it.confidence ?? 1.0);
          if (Number.isFinite(lat) && Number.isFinite(lon)) {
            dismissedIdsRef.current.delete(sid);
            upsertSurvivor(sid, lat, lon, conf, false);
          }
        });
      } else {
        const lines = text.split(/\r?\n/).filter(Boolean);
        const cols = lines[0].split(',').map((c) => c.trim().toLowerCase());
        lines.slice(1).forEach((line, idx) => {
          const vals = line.split(',');
          const get = (k: string) => vals[cols.indexOf(k)];
          const sid = Number(get('id') ?? idx + 1);
          const lat = Number(get('lat') ?? get('latitude'));
          const lon = Number(get('lon') ?? get('longitude'));
          const conf = Number(get('conf') ?? get('confidence') ?? 1.0);
          if (Number.isFinite(lat) && Number.isFinite(lon)) {
            dismissedIdsRef.current.delete(sid);
            upsertSurvivor(sid, lat, lon, conf, false);
          }
        });
      }
      setNote(`[Targets] Imported survivors from ${file.name}`);
    } catch (err) {
      setNote(`[Targets ERR] Import failed: ${err instanceof Error ? err.message : String(err)}`);
    }
  };

  const handleOpenLogsFolder = () => {
    bridgeApi
      .openLogsFolder()
      .then((res) => setNote(`[Logs] Opened ${res.path}`))
      .catch((err) => setNote(`[Logs ERR] ${err instanceof Error ? err.message : String(err)}`));
  };

  const handleSetServo = (channel: number, angle: number) => {
    setServoStatusText(`Sending ch${channel} → ${angle}°...`);
    setServoStatusOk(null);
    bridgeApi.setServo({ channel, angle }).catch((err) => {
      setServoStatusText(String(err));
      setServoStatusOk(false);
    });
  };

  const fcOnline = (connected || demoMode) && nowSec - lastFcHb < 3.5;
  const piOnline = (connected || demoMode) && nowSec - lastPiHb < 3.5;

  const mpHint =
    udpMode === 'udp_host'
      ? `Mission Planner: UDPCI → 127.0.0.1:${mpPort || '14550'}`
      : `Mission Planner: UDP → Port ${mpPort || '14550'}`;

  return (
    <div className="h-screen w-screen overflow-hidden flex flex-col bg-[#090d12] text-slate-100">
      {/* Row 1: Single Compact Header */}
      <HeaderBar
        wsOpen={wsOpen}
        connected={connected}
        demoMode={demoMode}
        ports={ports}
        port={port}
        baud={baud}
        mpPort={mpPort}
        udpMode={udpMode}
        fcOnline={fcOnline}
        piOnline={piOnline}
        stats={stats}
        connecting={connecting}
        onPortChange={setPort}
        onBaudChange={setBaud}
        onMpPortChange={setMpPort}
        onUdpModeChange={setUdpMode}
        onRefreshPorts={handleRefreshPorts}
        onToggleConnect={handleToggleConnect}
        onToggleDemo={handleToggleDemo}
      />

      {/* Row 2: Non-scrolling Resizable Tactical Grid */}
      <main ref={mainRef} className="flex-1 min-h-0 flex p-2 overflow-hidden">
        {/* LEFT COLUMN */}
        <section className="flex-1 min-w-[320px] min-h-0 flex flex-col gap-2 overflow-hidden">
          {/* Mission Planner Telemetry Strip */}
          <div className="grid grid-cols-6 xl:grid-cols-8 gap-1.5 shrink-0">
            <TlmCard label="Altitude" value={tlm.alt != null ? fmtNum(tlm.alt, 1) : '--'} unit="m" accent="text-sky-300" />
            <TlmCard label="GroundSpeed" value={tlm.groundspeed != null ? fmtNum(tlm.groundspeed, 1) : '--'} unit="m/s" />
            <TlmCard label="Dist to WP" value={tlm.dist_wp != null ? fmtNum(tlm.dist_wp, 1) : '--'} unit="m" />
            <TlmCard label="Yaw / Hdg" value={tlm.yaw != null ? fmtNum(tlm.yaw, 0) : '--'} unit="°" />
            <TlmCard label="Vert Speed" value={tlm.vspeed != null ? fmtSigned(tlm.vspeed, 1) : '--'} unit="m/s" />
            <TlmCard label="Dist Home" value={tlm.dist_mav != null ? fmtNum(tlm.dist_mav, 1) : '--'} unit="m" />
            <TlmCard
              label="Pitch / Roll"
              value={
                tlm.pitch != null && tlm.roll != null
                  ? `${fmtSigned(tlm.pitch, 0)}°/${fmtSigned(tlm.roll, 0)}°`
                  : '--'
              }
              unit=""
              className="hidden xl:flex"
            />
            <TlmCard
              label="Battery"
              value={tlm.battery_pct != null ? `${tlm.battery_pct}%` : tlm.battery_v != null ? `${fmtNum(tlm.battery_v, 1)}V` : '--'}
              unit={tlm.battery_pct != null && tlm.battery_v != null ? `${fmtNum(tlm.battery_v, 1)}V` : ''}
              accent={tlm.battery_pct != null && tlm.battery_pct <= 25 ? 'text-rose-300' : 'text-emerald-300'}
              className="hidden xl:flex"
            />
          </div>

          {/* 2 Side-by-Side Resizable Control Cards */}
          <div
            ref={cardsRowRef}
            style={cardsHeightPx > 0 ? { height: `${cardsHeightPx}px` } : undefined}
            className="flex shrink-0 min-w-0 overflow-hidden"
          >
            <div style={{ width: `${visionCardPct}%` }} className="min-w-[200px] shrink-0 flex flex-col">
              <VisionCard
                scripts={scoutScripts}
                activeScript={activeScoutScript}
                spec={scoutSpec}
                flags={scoutFlags}
                status={scoutStatus}
                controlsEnabled={controlsEnabled}
                onScriptChange={setActiveScoutScript}
                onQuickChange={applyQuickScoutChange}
                onEditFlags={() => setFlagModal('scout')}
                onStart={handleStartScout}
                onStop={handleStopScout}
              />
            </div>
            <SplitHandle
              direction="col"
              title="Resize Vision / Mission cards (double-click to reset)"
              onDrag={(dx) => {
                const total = cardsRowRef.current?.clientWidth || 760;
                setVisionCardPct((prev) => {
                  const next = Math.max(25, Math.min(75, prev + (dx / total) * 100));
                  localStorage.setItem('sarx.visionCardPct', next.toFixed(1));
                  return next;
                });
              }}
              onDoubleClick={() => {
                setVisionCardPct(50);
                localStorage.setItem('sarx.visionCardPct', '50');
              }}
            />
            <div className="flex-1 min-w-[220px] flex flex-col">
              <MissionCard
                scripts={missionScripts}
                activeScript={activeMissionScript}
                spec={missionSpec}
                flags={missionFlags}
                status={missionStatus}
                kmlFiles={kmlFiles}
                targetFiles={targetFiles}
                controlsEnabled={controlsEnabled}
                uploadingKml={uploadingKml}
                onScriptChange={handleMissionScriptChange}
                onQuickChange={applyQuickMissionChange}
                onUploadKmlFile={handleUploadKmlFile}
                onEditFlags={() => setFlagModal('mission')}
                onStart={handleStartMission}
                onStop={handleStopMission}
              />
            </div>
          </div>

          <SplitHandle
            direction="row"
            title="Resize Controls / Workspace height (double-click to reset)"
            onDrag={(dy) => {
              const cur = cardsHeightPx > 0 ? cardsHeightPx : cardsRowRef.current?.getBoundingClientRect().height || 140;
              const next = Math.max(120, Math.min(340, cur + dy));
              setCardsHeightPx(next);
              localStorage.setItem('sarx.cardsHeightPx', String(Math.round(next)));
            }}
            onDoubleClick={() => {
              setCardsHeightPx(0);
              localStorage.removeItem('sarx.cardsHeightPx');
            }}
          />

          {/* Bottom Tabbed Consoles / Survivors / Messages / Pi Shell */}
          <BottomWorkspace
            tab={workspaceTab}
            onTabChange={setWorkspaceTab}
            scoutScript={activeScoutScript}
            missionScript={activeMissionScript}
            scoutLogs={scoutLogs}
            missionLogs={missionLogs}
            messages={messages}
            shellLogs={shellLogs}
            survivors={survivorList}
            connected={connected}
            uploadingTargets={uploadingTargets}
            logStatus={logStatus}
            onOpenLogsFolder={handleOpenLogsFolder}
            onClearScoutLogs={() => setScoutLogs([])}
            onClearMissionLogs={() => setMissionLogs([])}
            onClearMessages={() => setMessages([])}
            onClearShellLogs={() => setShellLogs([])}
            onRefreshStatus={() => bridgeApi.sendCommand(cmdsRef.current.GET_STATUS).catch(() => {})}
            onRunShell={(cmd) => bridgeApi.sendShell(cmd).catch((err) => setNote(String(err)))}
            onCancelShell={() => bridgeApi.sendCommand(cmdsRef.current.SHELL_CANCEL).catch(() => {})}
            onToggleSurvivor={handleToggleSurvivor}
            onSetAllSurvivorsSend={handleSetAllSurvivorsSend}
            onAddManualSurvivor={handleAddManualSurvivor}
            onRemoveSurvivor={handleRemoveSurvivor}
            onClearSurvivors={handleClearSurvivors}
            onSyncSurvivors={handleSyncSurvivors}
            onUploadTargets={handleUploadTargets}
            onExportSurvivors={handleExportSurvivors}
            onImportSurvivorsFile={handleImportSurvivorsFile}
            onFocusSurvivor={(id) => setFocusSurvivorId(id)}
          />
        </section>

        {/* Horizontal Main Splitter */}
        <SplitHandle
          direction="col"
          title="Resize Left Workspace / Right Map & Video column (double-click to reset)"
          onDrag={(dx) => {
            const maxW = Math.max(460, (mainRef.current?.clientWidth || 1280) - 360);
            setRightPaneWidth((prev) => {
              const next = Math.max(290, Math.min(maxW, prev - dx));
              localStorage.setItem('sarx.rightPaneWidth', String(Math.round(next)));
              return next;
            });
          }}
          onDoubleClick={() => {
            setRightPaneWidth(430);
            localStorage.setItem('sarx.rightPaneWidth', '430');
          }}
        />

        {/* RIGHT COLUMN: Resizable Minimap + Camera Servo + FPV Video */}
        <aside
          ref={rightColRef}
          style={{ width: `${rightPaneWidth}px` }}
          className="shrink-0 min-h-0 flex flex-col overflow-hidden"
        >
          <div style={{ height: `${mapHeightPct}%` }} className="min-h-[150px] shrink-0 flex flex-col">
            <TacticalMap
              tlm={tlm}
              trail={trail}
              kmlPreview={kmlPreview}
              kmlLoading={kmlLoading}
              kmlError={kmlError}
              isScoutSweepSelected={isScoutSweepSelected}
              isScoutSweepRunning={isScoutSweepRunning}
              survivors={survivorList}
              focusSurvivorId={focusSurvivorId}
              expanded={mapExpanded}
              wsOpen={wsOpen}
              tileJob={tileJob}
              onToggleExpand={() => setMapExpanded((v) => !v)}
              onClearTrail={() => setTrail([])}
              onToggleSurvivorSend={handleToggleSurvivor}
              onRemoveSurvivor={handleRemoveSurvivor}
              onNotify={setNote}
            />
          </div>

          <SplitHandle
            direction="row"
            title="Resize Map / Video height (double-click to reset)"
            onDrag={(dy) => {
              const total = rightColRef.current?.clientHeight || 680;
              setMapHeightPct((prev) => {
                const next = Math.max(24, Math.min(82, prev + (dy / total) * 100));
                localStorage.setItem('sarx.mapHeightPct', next.toFixed(1));
                return next;
              });
            }}
            onDoubleClick={() => {
              setMapHeightPct(58);
              localStorage.setItem('sarx.mapHeightPct', '58');
            }}
          />

          <div className="flex-1 min-h-[180px] flex flex-col gap-2 overflow-hidden">
            <CamServoBar
              config={
                boot?.cam_servo ?? {
                  default_ch: 9,
                  min_ch: 9,
                  max_ch: 16,
                  pwm_0deg: 900,
                  pwm_90deg: 1880,
                  presets: [
                    { label: '-90° (Nadir)', angle: -90 },
                    { label: '-45° (Oblique)', angle: -45 },
                    { label: '0° (Horizon)', angle: 0 },
                  ],
                }
              }
              servoRaw={servoRaw}
              connected={connected}
              statusText={servoStatusText}
              statusOk={servoStatusOk}
              onSetServo={handleSetServo}
            />

            <div className="flex-1 min-h-0">
              <VideoPanel
                config={
                  boot?.video ?? {
                    available: false,
                    default_source: '1',
                    default_backend: 'DirectShow (USB)',
                    backends: ['DirectShow (USB)', 'Auto'],
                    resolutions: ['Auto', '640x480 (NTSC)', '720x480 (NTSC)', '720x576 (PAL)', '1280x720'],
                  }
                }
                status={videoStatus}
                sources={videoSources}
                onScan={(backend) => bridgeApi.scanVideo(backend).catch((err) => setNote(String(err)))}
                onStart={(params) => bridgeApi.startVideo(params).catch((err) => setNote(String(err)))}
                onStop={() => bridgeApi.stopVideo().catch((err) => setNote(String(err)))}
                onToggleHud={(hud) => bridgeApi.setVideoHud(hud).catch(() => {})}
                onSnapshot={() => bridgeApi.snapshotVideo().catch((err) => setNote(String(err)))}
              />
            </div>
          </div>
        </aside>
      </main>

      {/* Row 3: Slim Status Footer */}
      <footer className="h-6 shrink-0 bg-[#0b1016] border-t border-slate-800/90 px-3 flex items-center justify-between gap-4 text-[10px] text-slate-400">
        <div className="truncate font-mono text-slate-300" title={note}>
          {note}
        </div>
        <div className="flex items-center gap-3 shrink-0 font-mono">
          {demoMode && <span className="text-amber-300 font-bold">DEMO SIM</span>}
          {isTauriRuntime() && <span className="text-sky-300 font-bold">TAURI</span>}
          {logStatus && (
            <button
              onClick={handleOpenLogsFolder}
              className="text-emerald-300/90 hover:text-emerald-200 cursor-pointer"
              title={`Actively storing logs in ${logStatus.session_dir}`}
            >
              REC: {logStatus.session_id}
            </button>
          )}
          <button
            onClick={handleResetLayout}
            className="text-slate-400 hover:text-sky-300 cursor-pointer"
            title="Reset all resizable panel sizes"
          >
            Reset Layout
          </button>
          <span>{mpHint}</span>
        </div>
      </footer>

      {/* Flag Editor Modal */}
      <FlagEditorModal
        open={flagModal !== null}
        title={
          flagModal === 'scout'
            ? `Vision Flags (${activeScoutScript})`
            : `Mission Flags (${activeMissionScript})`
        }
        spec={flagModal === 'scout' ? scoutSpec : missionSpec}
        values={flagModal === 'scout' ? scoutFlags : missionFlags}
        onClose={() => setFlagModal(null)}
        onApply={(next) => {
          if (flagModal === 'scout') {
            setScoutFlagsByScript((prev) => ({ ...prev, [activeScoutScript]: next }));
          } else {
            setMissionFlagsByScript((prev) => ({ ...prev, [activeMissionScript]: next }));
          }
        }}
      />
    </div>
  );
}

function TlmCard({
  label,
  value,
  unit,
  accent = 'text-slate-100',
  className = 'flex',
}: {
  label: string;
  value: string;
  unit: string;
  accent?: string;
  className?: string;
}) {
  return (
    <div
      className={`${className} flex-col justify-center bg-[#0e141c] border border-slate-800/90 rounded-lg px-2.5 py-1.5 min-w-0`}
    >
      <span className="text-[9px] uppercase tracking-wider text-slate-400 font-semibold truncate">
        {label}
      </span>
      <div className="flex items-baseline gap-1 leading-tight mt-0.5">
        <span className={`text-[15px] font-bold font-mono tabular-nums truncate ${accent}`}>
          {value}
        </span>
        {unit && <span className="text-[9.5px] text-slate-500 font-mono">{unit}</span>}
      </div>
    </div>
  );
}
