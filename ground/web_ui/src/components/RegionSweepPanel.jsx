import { useState } from 'react'
import { generateSweepWaypoints, polygonAreaSqM } from '../utils/sweep.js'

export default function RegionSweepPanel({
  planMode,
  setPlanMode,
  regionPoints,
  setRegionPoints,
  cruiseAlt,
  position,
  onGenerateSweep,
}) {
  const [spacingM, setSpacingM] = useState(15)
  const [autoAngle, setAutoAngle] = useState(true)
  const [angleDeg, setAngleDeg] = useState(0)
  const [returnToLaunch, setReturnToLaunch] = useState(true)
  const [error, setError] = useState(null)

  const area = polygonAreaSqM(regionPoints)

  const handleSweep = () => {
    const res = generateSweepWaypoints(regionPoints, {
      spacingM,
      angleDeg,
      autoAngle,
      altM: cruiseAlt,
      returnToLaunch,
      dronePos: position,
    })
    if (res.error) {
      setError(res.error)
      return
    }
    setError(null)
    onGenerateSweep(res.waypoints)
  }

  const createBoxNearDrone = () => {
    if (!position || !position.lat || !position.lon) return
    const dLat = 60 / 111320
    const dLon = 80 / (111320 * Math.cos((position.lat * Math.PI) / 180))
    const lat = position.lat
    const lon = position.lon
    setRegionPoints([
      { lat: Number((lat + dLat).toFixed(7)), lon: Number((lon - dLon / 2).toFixed(7)) },
      { lat: Number((lat + dLat).toFixed(7)), lon: Number((lon + dLon / 2).toFixed(7)) },
      { lat: Number(lat.toFixed(7)), lon: Number((lon + dLon / 2).toFixed(7)) },
      { lat: Number(lat.toFixed(7)), lon: Number((lon - dLon / 2).toFixed(7)) },
    ])
    setPlanMode('region')
    setError(null)
  }

  return (
    <div className="panel">
      <h3>Region Sweep Planner</h3>
      <div className="btn-row" style={{ marginTop: 0, marginBottom: '8px' }}>
        <button
          className={`btn small ${planMode === 'waypoints' ? 'primary' : ''}`}
          onClick={() => setPlanMode('waypoints')}
        >
          📍 Waypoint Mode
        </button>
        <button
          className={`btn small ${planMode === 'region' ? 'primary' : ''}`}
          onClick={() => setPlanMode('region')}
        >
          ⬡ Draw Region
        </button>
      </div>

      {planMode === 'region' && (
        <p className="hint" style={{ marginTop: 0, marginBottom: '8px' }}>
          Click on the map to add enclosed region corners ({regionPoints.length} pts ·{' '}
          {area >= 10000 ? `${(area / 10000).toFixed(2)} ha` : `${area.toFixed(0)} m²`}).
          Right-click a corner to remove.
        </p>
      )}

      <div className="alt-row" style={{ marginBottom: '8px', flexWrap: 'wrap' }}>
        <label>
          Spacing (m)
          <input
            type="number"
            min="2"
            max="100"
            value={spacingM}
            onChange={(e) => setSpacingM(Number(e.target.value))}
          />
        </label>
        {!autoAngle && (
          <label>
            Angle (°)
            <input
              type="number"
              min="0"
              max="180"
              value={angleDeg}
              onChange={(e) => setAngleDeg(Number(e.target.value))}
            />
          </label>
        )}
      </div>

      <div style={{ display: 'flex', flexDirection: 'column', gap: '4px', marginBottom: '8px', fontSize: '12px', color: 'var(--muted)' }}>
        <label style={{ display: 'flex', alignItems: 'center', gap: '6px', cursor: 'pointer' }}>
          <input
            type="checkbox"
            checked={autoAngle}
            onChange={(e) => setAutoAngle(e.target.checked)}
          />
          Auto-align sweep with longest edge
        </label>
        <label style={{ display: 'flex', alignItems: 'center', gap: '6px', cursor: 'pointer' }}>
          <input
            type="checkbox"
            checked={returnToLaunch}
            onChange={(e) => setReturnToLaunch(e.target.checked)}
          />
          Return to launch/start to land
        </label>
      </div>

      <div className="btn-row">
        <button
          className="btn go small"
          disabled={regionPoints.length < 3}
          onClick={handleSweep}
        >
          🧹 Sweep Region
        </button>
        <button
          className="btn small"
          disabled={!position}
          onClick={createBoxNearDrone}
          title="Create a sample 60x80m enclosed region near the drone"
        >
          Box at Drone
        </button>
        {regionPoints.length > 0 && (
          <button
            className="btn small ghost"
            style={{ marginTop: 0 }}
            onClick={() => { setRegionPoints([]); setError(null) }}
          >
            Clear
          </button>
        )}
      </div>

      {error && <p className="error">{error}</p>}
    </div>
  )
}
