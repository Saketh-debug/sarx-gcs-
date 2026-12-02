import { useState, useCallback, useEffect } from 'react'
import MapView from './components/MapView.jsx'
import KmlUploader from './components/KmlUploader.jsx'
import WaypointEditor from './components/WaypointEditor.jsx'
import MissionControls from './components/MissionControls.jsx'
import StatusPanel from './components/StatusPanel.jsx'
import RegionSweepPanel from './components/RegionSweepPanel.jsx'
import FailsafeBanner from './components/FailsafeBanner.jsx'
import LiveLogPanel from './components/LiveLogPanel.jsx'
import DiagnosticsView from './components/DiagnosticsView.jsx'
import PersonDetectPopup from './components/PersonDetectPopup.jsx'
import { useRouterSocket } from './utils/ws.js'

export default function App() {
  const getInitialTab = () => {
    const hash = window.location.hash.toLowerCase()
    if (hash.includes('diag')) return 'diagnostics'
    if (hash.includes('person-test')) return 'person-test'
    return 'mission'
  }

  const [currentTab, setCurrentTab] = useState(getInitialTab)
  const [waypoints, setWaypoints] = useState([])
  const [regionPoints, setRegionPoints] = useState([])
  const [planMode, setPlanMode] = useState('waypoints')
  const [cruiseAlt, setCruiseAlt] = useState(15)
  const [popupDismissedStage, setPopupDismissedStage] = useState(null)

  const switchTab = (tab) => {
    setCurrentTab(tab)
    if (tab === 'diagnostics') window.location.hash = '/diagnostics'
    else if (tab === 'person-test') window.location.hash = '/person-test'
    else window.location.hash = '/mission'
  }

  useEffect(() => {
    const onHashChange = () => {
      const hash = window.location.hash.toLowerCase()
      if (hash.includes('diag')) setCurrentTab('diagnostics')
      else if (hash.includes('person-test')) setCurrentTab('person-test')
      else setCurrentTab('mission')
    }
    window.addEventListener('hashchange', onHashChange)
    return () => window.removeEventListener('hashchange', onHashChange)
  }, [])
  const {
    connected,
    position,
    heartbeat,
    status,
    ack,
    gps,
    sysStatus,
    attitude,
    radio,
    linkStats,
    pong,
    logs,
    clearLogs,
    failsafes,
    dismissFailsafe,
    clearFailsafes,
    send,
    sendPing,
  } = useRouterSocket()

  const addWaypoint = useCallback((lat, lon) => {
    setWaypoints((wps) => [...wps, { lat, lon, alt: cruiseAlt }])
  }, [cruiseAlt])

  const moveWaypoint = useCallback((i, lat, lon) => {
    setWaypoints((wps) => wps.map((w, k) => (k === i ? { ...w, lat, lon } : w)))
  }, [])

  const deleteWaypoint = useCallback((i) => {
    setWaypoints((wps) => wps.filter((_, k) => k !== i))
  }, [])

  const addRegionPoint = useCallback((lat, lon) => {
    setRegionPoints((pts) => [...pts, { lat, lon }])
  }, [])

  const moveRegionPoint = useCallback((i, lat, lon) => {
    setRegionPoints((pts) => pts.map((p, k) => (k === i ? { lat, lon } : p)))
  }, [])

  const deleteRegionPoint = useCallback((i) => {
    setRegionPoints((pts) => pts.filter((_, k) => k !== i))
  }, [])

  const piOnline = connected && Boolean(linkStats?.pi_online)
  const fcOnline = connected && Boolean(heartbeat) && (linkStats?.hb_age == null || linkStats.hb_age < 3.5)

  return (
    <div className="app-container">
      {/* Top Header Navigation Bar */}
      <header className="top-nav">
        <div className="brand-area">
          <h1>SARX COMPANION GCS</h1>
          <span className={`status-tag ${connected ? 'online' : 'offline'}`}>
            <span className="dot" style={{ width: 6, height: 6, borderRadius: '50%', background: connected ? '#4caf50' : '#d9534f' }}></span>
            {connected ? 'ROUTER ONLINE' : 'ROUTER OFFLINE'}
          </span>
          <span className={`status-tag ${piOnline ? 'online' : 'offline'}`} title={linkStats?.pi_age != null ? `Last Pi msg ${linkStats.pi_age}s ago` : 'Waiting for Pi'}>
            <span className="dot" style={{ width: 6, height: 6, borderRadius: '50%', background: piOnline ? '#4caf50' : '#d9534f' }}></span>
            {piOnline ? `PI↔GCS ONLINE${pong?.rtt_ms != null ? ` (${pong.rtt_ms}ms)` : ''}` : 'PI↔GCS OFFLINE'}
          </span>
          {fcOnline && heartbeat && (
            <span className="status-tag online">
              {heartbeat.mode} {heartbeat.armed ? '· ARMED' : '· DISARMED'}
            </span>
          )}
        </div>
        <nav className="nav-tabs">
          <button
            className={`nav-tab ${currentTab === 'mission' ? 'active' : ''}`}
            onClick={() => switchTab('mission')}
          >
            🗺️ Auto Fly / Mission Operations
          </button>
          <button
            className={`nav-tab ${currentTab === 'person-test' ? 'active' : ''}`}
            onClick={() => switchTab('person-test')}
          >
            🧍 Person-Detect Test
          </button>
          <button
            className={`nav-tab ${currentTab === 'diagnostics' ? 'active' : ''}`}
            onClick={() => switchTab('diagnostics')}
          >
            🛠️ Hardware & Telemetry Tests
          </button>
        </nav>
      </header>

      {/* Failsafe Alert Banner (visible across all tabs) */}
      <FailsafeBanner
        failsafes={failsafes}
        onDismiss={dismissFailsafe}
        onClearAll={clearFailsafes}
      />

      {/* Main Content Area */}
      {currentTab === 'mission' || currentTab === 'person-test' ? (
        <div className="app">
          {currentTab === 'person-test' && status?.ps && popupDismissedStage !== status.ps && (
            <PersonDetectPopup
              stage={status.ps}
              coords={status.p}
              onDismiss={() => setPopupDismissedStage(status.ps)}
            />
          )}
          <div className="map-column">
            {currentTab === 'person-test' && (
              <div className="person-test-banner">
                <strong>Person-Detect Test Mode:</strong> On first person detection, the drone navigates to that coordinate at waypoint altitude, performs a 360° yaw rotation, alerts here, and resumes waypoints.
              </div>
            )}
            <div className="map-wrap">
              <MapView
                waypoints={waypoints}
                regionPoints={regionPoints}
                planMode={planMode}
                position={position}
                detectedPerson={currentTab === 'person-test' && Array.isArray(status?.p) ? status.p : null}
                onAddWaypoint={addWaypoint}
                onMoveWaypoint={moveWaypoint}
                onDeleteWaypoint={deleteWaypoint}
                onAddRegionPoint={addRegionPoint}
                onMoveRegionPoint={moveRegionPoint}
                onDeleteRegionPoint={deleteRegionPoint}
              />
            </div>
            <LiveLogPanel logs={logs} onClear={clearLogs} />
          </div>
          <aside className="sidebar">
            <KmlUploader onLoaded={setWaypoints} cruiseAlt={cruiseAlt} />
            <RegionSweepPanel
              planMode={planMode}
              setPlanMode={setPlanMode}
              regionPoints={regionPoints}
              setRegionPoints={setRegionPoints}
              cruiseAlt={cruiseAlt}
              position={position}
              onGenerateSweep={(wps) => setWaypoints(wps)}
            />
            <WaypointEditor
              waypoints={waypoints}
              position={position}
              cruiseAlt={cruiseAlt}
              setCruiseAlt={setCruiseAlt}
              onChange={setWaypoints}
              onClear={() => setWaypoints([])}
            />
            <MissionControls
              waypoints={waypoints}
              connected={connected}
              piOnline={piOnline}
              heartbeat={heartbeat}
              position={position}
              status={status}
              send={send}
              ackOk={ack?.ok}
              startCmd={currentTab === 'person-test' ? 'start_person_test' : 'start'}
              startLabel={currentTab === 'person-test' ? 'Start Person-Detect Test' : 'Start Mission'}
            />
            <StatusPanel
              connected={connected}
              piOnline={piOnline}
              linkStats={linkStats}
              pong={pong}
              sendPing={sendPing}
              heartbeat={heartbeat}
              status={status}
              ack={ack}
            />
          </aside>
        </div>
      ) : (
        <DiagnosticsView
          connected={connected}
          heartbeat={heartbeat}
          status={status}
          ack={ack}
          gps={gps}
          sysStatus={sysStatus}
          attitude={attitude}
          radio={radio}
          linkStats={linkStats}
          pong={pong}
          send={send}
          sendPing={sendPing}
        />
      )}
    </div>
  )
}
