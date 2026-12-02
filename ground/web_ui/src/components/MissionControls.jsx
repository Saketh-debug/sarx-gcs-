import { useState, useEffect } from 'react'

export default function MissionControls({
  waypoints,
  connected,
  piOnline,
  heartbeat,
  position,
  status,
  send,
  ackOk,
  startCmd = 'start',
  startLabel = 'Start Mission',
}) {
  const [sent, setSent] = useState(false)
  const [takeoffAlt, setTakeoffAlt] = useState(15)
  const isArmed = Boolean(heartbeat?.armed)
  const isAirborne = Boolean(isArmed && (position?.alt ?? 0) >= 1.5)
  const visionState = status?.v // undefined = offline/not running, 0 = standby, 1 = active/recording
  const visionActive = visionState === 1
  const canTransmit = connected && piOnline && waypoints.length >= 1
  const canStart = sent && Boolean(ackOk) && isArmed

  // Reset sent flag whenever the waypoint list changes so stale ACKs can't start an edited mission
  useEffect(() => {
    setSent(false)
  }, [waypoints])

  const transmit = () => {
    if (send({ kind: 'mission', waypoints })) setSent(true)
  }
  const start = () => send({ kind: 'command', cmd: startCmd, alt: Number(takeoffAlt) })
  const abort = () => send({ kind: 'command', cmd: 'abort' })
  const takeoff = () => send({ kind: 'command', cmd: 'takeoff', alt: Number(takeoffAlt) })
  const land = () => send({ kind: 'command', cmd: 'land' })
  const arm = () => send({ kind: 'command', cmd: 'arm' })
  const disarm = () => send({ kind: 'command', cmd: 'disarm' })
  const startVision = () => send({ kind: 'command', cmd: 'vision_start' })
  const stopVision = () => send({ kind: 'command', cmd: 'vision_stop' })

  return (
    <div className="panel">
      <h3>3 · Arm / Disarm Safety Gate</h3>
      <div className="btn-row" style={{ marginTop: 0, marginBottom: '6px' }}>
        <button
          className="btn small"
          style={{ background: '#b8860b', color: '#fff' }}
          disabled={!connected || !piOnline || isArmed || isAirborne}
          onClick={arm}
          title="Arm motors on the ground (required before Start Mission; props off for bench testing)"
        >
          ⚡ Arm
        </button>
        <button
          className="btn stop small"
          disabled={!connected || !piOnline || !isArmed || isAirborne}
          onClick={disarm}
          title="Disarm motors while on the ground"
        >
          🛑 Disarm
        </button>
      </div>
      <p className="hint small" style={{ marginBottom: '12px' }}>
        Two-step safety: click <b>Arm</b> on the ground before <b>Start Mission</b> (props off for bench test).
      </p>

      <h3>4 · Direct Flight Controls</h3>
      <div className="alt-row" style={{ marginBottom: '8px' }}>
        <label>Takeoff Alt (m)
          <input type="number" min="1" max="120" value={takeoffAlt}
            onChange={(e) => setTakeoffAlt(Number(e.target.value))} />
        </label>
        <button className="btn primary small" disabled={!connected || !piOnline} onClick={takeoff}>
          🛫 Takeoff
        </button>
        <button className="btn stop small" disabled={!connected || !piOnline} onClick={land}>
          🛬 Land
        </button>
      </div>

      <h3 style={{ marginTop: '16px' }}>5 · Mission Dispatch</h3>
      <button className="btn primary" disabled={!canTransmit} onClick={transmit}>
        Transmit mission
      </button>
      <div className="btn-row">
        <button className="btn go" disabled={!canStart} onClick={start}>
          {startLabel}
        </button>
        <button className="btn stop" disabled={!connected} onClick={abort}>
          Abort / Hold
        </button>
      </div>
      {!connected && <p className="hint">Waiting for router link…</p>}
      {connected && !piOnline && <p className="hint">Router online — waiting for Pi autonomy link…</p>}
      {sent && !ackOk && <p className="hint">Mission sent — waiting for Pi ACK…</p>}
      {sent && ackOk && !isArmed && (
        <p className="hint">Mission ACKed — click <b>Arm</b>, then <b>Start Mission</b> (within 10s on ArduPilot).</p>
      )}
      <p className="hint small">
        Keep a hand on the RC flight-mode switch. Moving off GUIDED revokes
        autonomy instantly.
      </p>

      <h3 style={{ marginTop: '16px' }}>6 · Human Detection &amp; Recording</h3>
      <div className="btn-row" style={{ marginTop: 0, marginBottom: '6px' }}>
        <button
          className="btn go small"
          disabled={!connected || !piOnline || visionActive}
          onClick={startVision}
          title="Start ONNX human detection and MP4 recording on Pi"
        >
          ▶ Start Model &amp; Rec
        </button>
        <button
          className="btn stop small"
          disabled={!connected || !piOnline || visionState === 0}
          onClick={stopVision}
          title="Pause detection and save/finalize MP4 recording on Pi"
        >
          ⏹ Stop &amp; Save
        </button>
      </div>
      <p className="hint small">
        {visionState === 1
          ? `Recording & detecting active (${status?.c ?? 0} survivors).`
          : visionState === 0
            ? 'Vision in STANDBY (auto-starts on Takeoff / Mission).'
            : 'Waiting for Pi vision status…'}
      </p>
    </div>
  )
}
