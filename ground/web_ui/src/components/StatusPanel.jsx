// Live link + FSM status. Mission Planner remains the primary GCS; this is a
// compact companion-status readout.
const FSM_LABEL = {
  BOOT: 'Booting', IDLE: 'Idle', PREARM: 'Pre-arm checks', TAKEOFF: 'Taking off',
  HOVER: 'Hovering (Guided)', EXPLORE: 'Flying waypoints', NAV_LAND: 'To landing point', LAND: 'Landing',
}

export default function StatusPanel({ connected, piOnline, linkStats, pong, sendPing, heartbeat, status, ack }) {
  return (
    <div className="panel">
      <div style={{ display: 'flex', justifyContent: 'space-between', alignItems: 'center', marginBottom: '8px' }}>
        <h3 style={{ margin: 0 }}>Status</h3>
        <button className="btn small" disabled={!connected} onClick={sendPing} title="Test Pi <-> GCS round-trip latency">
          ⚡ Ping Pi
        </button>
      </div>
      <div className="stat">
        <span>Router link</span>
        <b className={connected ? 'ok' : 'bad'}>{connected ? 'connected' : 'offline'}</b>
      </div>
      <div className="stat">
        <span>Pi &harr; GCS link</span>
        <b className={piOnline ? 'ok' : 'bad'}>
          {piOnline
            ? `online${pong?.rtt_ms != null ? ` (${pong.rtt_ms} ms)` : ''}`
            : (linkStats?.pi_age != null ? `offline (${linkStats.pi_age}s ago)` : 'offline')}
        </b>
      </div>
      <div className="stat">
        <span>Vehicle</span>
        <b>{heartbeat ? `${heartbeat.mode}${heartbeat.armed ? ' · ARMED' : ' · DISARMED'}` : '—'}</b>
      </div>
      <div className="stat">
        <span>Autonomy</span>
        <b>{status ? (FSM_LABEL[status.s] || status.s) : '—'}</b>
      </div>
      <div className="stat">
        <span>Vision / Rec</span>
        <b className={status?.v === 1 ? 'ok' : ''}>
          {status?.v === 1
            ? `RECORDING (${status?.c ?? 0} found)`
            : status?.v === 0
              ? 'Standby'
              : '—'}
        </b>
      </div>
      {status && status.n > 0 && (
        <div className="stat">
          <span>Progress</span>
          <b>{status.s === 'NAV_LAND' ? `Landing (${status.n}/${status.n})` : `wp ${Math.min(status.i + 1, status.n)} / ${status.n}`}</b>
        </div>
      )}
      {status && status.m && <p className="hint">{status.m}</p>}
      {ack && (
        <p className={ack.ok ? 'ok' : 'error'}>
          {ack.ok ? `Mission loaded ✓ (${ack.count} wp)` : 'Mission rejected ✗'}
        </p>
      )}
    </div>
  )
}
