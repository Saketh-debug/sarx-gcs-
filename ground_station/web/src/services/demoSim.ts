import type { BridgeEvent, KmlPreview } from '../types';
import { bearingDeg, haversineM, nowMpTimestamp } from '../utils/format';

/**
 * Clearly-labeled offline simulation helper for testing the minimap,
 * artificial horizon, boundary + running-only waypoints, and survivor markers
 * without physical DroneBridge/Pixhawk hardware attached.
 */
export class DemoSimulator {
  private timer: number | null = null;
  private onEvent: (ev: BridgeEvent) => void;
  private getPreview: () => KmlPreview | null;
  private t = 0;
  private wpIdx = 0;
  private lat = 17.51946;
  private lon = 78.36652;
  private homeLat = 17.51942;
  private homeLon = 78.36655;
  private alt = 0;
  private yaw = 0;
  private scoutRunning = false;
  private missionRunning = false;
  private emittedSurvivors = new Set<number>();

  constructor(onEvent: (ev: BridgeEvent) => void, getPreview: () => KmlPreview | null) {
    this.onEvent = onEvent;
    this.getPreview = getPreview;
  }

  start(): void {
    if (this.timer !== null) return;
    this.t = 0;
    this.wpIdx = 0;
    this.emittedSurvivors.clear();
    const preview = this.getPreview();
    if (preview && preview.boundary.length > 0) {
      this.homeLat = preview.boundary[0][0];
      this.homeLon = preview.boundary[0][1];
      this.lat = this.homeLat;
      this.lon = this.homeLon;
    }

    this.onEvent({
      kind: 'statustext',
      text: `${nowMpTimestamp()} : [DEMO] Simulation started (no live hardware)`,
    });
    this.emitStatus();

    this.timer = window.setInterval(() => this.tick(), 200);
  }

  stop(): void {
    if (this.timer !== null) {
      window.clearInterval(this.timer);
      this.timer = null;
    }
    this.scoutRunning = false;
    this.missionRunning = false;
    this.emitStatus();
  }

  setScoutRunning(running: boolean): void {
    this.scoutRunning = running;
    this.onEvent({
      kind: 'log',
      data: {
        target: 1,
        line: running
          ? '[DEMO] pi_scout_runner.py started (simulated detection active)'
          : '[DEMO] pi_scout_runner.py stopped',
      },
    });
    this.emitStatus();
  }

  setMissionRunning(running: boolean): void {
    this.missionRunning = running;
    if (running) {
      this.wpIdx = 0;
      const preview = this.getPreview();
      if (preview && preview.waypoints.length > 0) {
        this.homeLat = preview.waypoints[0][0] - 0.00004;
        this.homeLon = preview.waypoints[0][1] - 0.00003;
      }
    }
    this.onEvent({
      kind: 'log',
      data: {
        target: 2,
        line: running
          ? '[DEMO] scout_sweep.py active — following planned sweep waypoints'
          : '[DEMO] scout_sweep.py stopped',
      },
    });
    this.emitStatus();
  }

  private emitStatus(): void {
    this.onEvent({
      kind: 'status',
      data: {
        scout_running: this.scoutRunning,
        scout_code: this.scoutRunning ? null : 0,
        mission_running: this.missionRunning,
        mission_code: this.missionRunning ? null : 0,
        survivor_count: this.emittedSurvivors.size,
      },
    });
  }

  private tick(): void {
    this.t += 0.2;
    const nowSec = Date.now() / 1000;
    this.onEvent({ kind: 'fc_hb', ts: nowSec, sysid: 1 });
    this.onEvent({ kind: 'pi_hb', ts: nowSec, sysid: 1 });

    const preview = this.getPreview();
    const wps = preview?.waypoints ?? [];
    let distWp = 0;
    let gs = 0;
    let pitch = 0;
    let roll = 0;
    let vspeed = 0;

    if (this.missionRunning && wps.length >= 2) {
      const target = wps[this.wpIdx % wps.length];
      distWp = haversineM(this.lat, this.lon, target[0], target[1]);
      const targetBrg = bearingDeg(this.lat, this.lon, target[0], target[1]);
      this.yaw = targetBrg;
      gs = 3.2;
      const stepM = gs * 0.2;
      if (distWp <= Math.max(0.8, stepM)) {
        this.lat = target[0];
        this.lon = target[1];
        this.wpIdx = (this.wpIdx + 1) % wps.length;
        this.onEvent({
          kind: 'log',
          data: {
            target: 2,
            line: `[DEMO] Reached WP ${this.wpIdx + 1}/${wps.length}`,
          },
        });
      } else {
        const frac = stepM / distWp;
        this.lat += (target[0] - this.lat) * frac;
        this.lon += (target[1] - this.lon) * frac;
      }
      this.alt += (10.0 - this.alt) * 0.15;
      vspeed = (10.0 - this.alt) * 0.6;
      pitch = -4.5 + Math.sin(this.t * 1.4) * 1.8;
      roll = Math.cos(this.t * 1.1) * 3.2;

      // Drop simulated survivor markers as scout sweeps
      if (this.scoutRunning && this.t > 2.5 && this.emittedSurvivors.size < 3) {
        const nextId = this.emittedSurvivors.size + 1;
        if (this.t > nextId * 3.0) {
          this.emittedSurvivors.add(nextId);
          this.onEvent({
            kind: 'survivor',
            data: {
              id: nextId,
              lat: this.lat + (nextId % 2 === 0 ? 0.00003 : -0.000025),
              lon: this.lon + (nextId === 2 ? -0.00003 : 0.00002),
              conf: 0.72 + nextId * 0.06,
              in_center: true,
            },
          });
        }
      }
    } else {
      this.yaw = (this.yaw + 0.6) % 360;
      this.alt += (0.0 - this.alt) * 0.12;
      pitch = Math.sin(this.t * 0.8) * 1.2;
      roll = Math.cos(this.t * 0.7) * 1.0;
    }

    this.onEvent({
      kind: 'tlm',
      data: {
        lat: this.lat,
        lon: this.lon,
        home_lat: this.homeLat,
        home_lon: this.homeLon,
        alt: this.alt,
        alt_msl: 545.2 + this.alt,
        groundspeed: gs,
        airspeed: gs * 1.04,
        vspeed,
        yaw: this.yaw,
        heading: this.yaw,
        pitch,
        roll,
        throttle: this.missionRunning ? 52 : 0,
        dist_wp: distWp,
        dist_mav: haversineM(this.homeLat, this.homeLon, this.lat, this.lon),
        fix_type: 3,
        fix_name: '3D_FIX',
        satellites: 14,
        hdop: 0.8,
        battery_v: 15.8 - Math.min(0.9, this.t * 0.004),
        battery_a: this.missionRunning ? 14.2 : 1.1,
        battery_pct: Math.max(20, Math.round(94 - this.t * 0.12)),
        mode: this.missionRunning ? 'GUIDED' : 'LOITER',
        armed: this.missionRunning,
      },
    });
  }
}
