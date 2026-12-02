import { useEffect, useRef, useState, useCallback } from 'react'

const FAILSAFE_NOTE_RE = /heartbeat lost|low batt|failsafe|takeoff timeout|arm rejected|prearm fail|rejected:|disarmed -> idle/i
const FC_FAILSAFE_TEXT_RE = /failsafe|battery|ekf|crash|gps glitch|radio|gcs|thr_fs/i

// Connects to the ground router's WebSocket, auto-reconnecting. Exposes the
// latest telemetry/status, live event logs, failsafe alerts, and send().
export function useRouterSocket(url = 'ws://127.0.0.1:8080') {
  const [connected, setConnected] = useState(false)
  const [position, setPosition] = useState(null)   // { lat, lon, alt, hdg }
  const [heartbeat, setHeartbeat] = useState(null)  // { armed, mode, sys_id, comp_id }
  const [status, setStatus] = useState(null)        // { s, i, n, m }
  const [ack, setAck] = useState(null)              // { ok, count, crc }
  const [gps, setGps] = useState(null)              // { fix_type, satellites, hdop }
  const [sysStatus, setSysStatus] = useState(null)  // { voltage, current, battery_remaining }
  const [attitude, setAttitude] = useState(null)    // { roll, pitch, yaw }
  const [radio, setRadio] = useState(null)          // { rssi, remrssi, rxerrors, fixed, noise }
  const [linkStats, setLinkStats] = useState(null)  // { rate_hz, total_packets, hb_age, pi_online, pi_age }
  const [pong, setPong] = useState(null)            // { rtt_ms, t }
  const [logs, setLogs] = useState([])              // [{ id, time, msg, type }]
  const [failsafes, setFailsafes] = useState([])    // [{ id, title, detail, level, time }]
  const wsRef = useRef(null)

  const prevRef = useRef({
    hbMode: null,
    hbArmed: null,
    fsmState: null,
    fsmNote: null,
    visionActive: null,
    personStage: null,
    piOnline: null,
    hbLost: false,
  })

  const pushLog = useCallback((msg, type = 'info') => {
    const time = new Date().toLocaleTimeString()
    setLogs((prev) => [{ id: Date.now() + Math.random(), time, msg, type }, ...prev.slice(0, 99)])
  }, [])

  const triggerFailsafe = useCallback((title, detail, level = 'critical') => {
    const time = new Date().toLocaleTimeString()
    setFailsafes((prev) => {
      if (prev.length > 0 && prev[0].title === title && prev[0].detail === detail) return prev
      return [{ id: Date.now() + Math.random(), title, detail, level, time }, ...prev.slice(0, 4)]
    })
  }, [])

  const dismissFailsafe = useCallback((id) => {
    setFailsafes((prev) => prev.filter((f) => f.id !== id))
  }, [])

  const clearFailsafes = useCallback(() => setFailsafes([]), [])
  const clearLogs = useCallback(() => setLogs([]), [])

  useEffect(() => {
    let closed = false
    let retry

    const connect = () => {
      const ws = new WebSocket(url)
      wsRef.current = ws
      ws.onopen = () => {
        setConnected(true)
        pushLog('Ground Router WebSocket connected', 'success')
      }
      ws.onclose = () => {
        setConnected((was) => {
          if (was) pushLog('Ground Router WebSocket disconnected', 'error')
          return false
        })
        if (!closed) retry = setTimeout(connect, 1500)
      }
      ws.onerror = () => ws.close()
      ws.onmessage = (ev) => {
        let msg
        try { msg = JSON.parse(ev.data) } catch { return }
        switch (msg.kind) {
          case 'position':
            setPosition(msg)
            break
          case 'heartbeat': {
            setHeartbeat(msg)
            const p = prevRef.current
            if (p.hbMode !== msg.mode || p.hbArmed !== msg.armed) {
              p.hbMode = msg.mode
              p.hbArmed = msg.armed
              pushLog(`FC Heartbeat: Mode=${msg.mode}, ${msg.armed ? 'ARMED' : 'DISARMED'}`, msg.armed ? 'warn' : 'info')
            }
            break
          }
          case 'status': {
            setStatus(msg)
            const p = prevRef.current
            const note = msg.m || ''
            if (p.fsmState !== msg.s || (note && p.fsmNote !== note && !note.startsWith('wp') && !note.startsWith('to-land'))) {
              p.fsmState = msg.s
              p.fsmNote = note
              const isFs = FAILSAFE_NOTE_RE.test(note)
              pushLog(`Autonomy FSM: ${msg.s}${note ? ` — ${note}` : ''}`, isFs ? 'error' : 'info')
              if (isFs) {
                triggerFailsafe('Autonomy Failsafe / Alert', `${msg.s}: ${note}`, 'critical')
              }
            }
            if (msg.v !== undefined && p.visionActive !== msg.v) {
              p.visionActive = msg.v
              pushLog(
                msg.v === 1 ? 'Vision: Human detection & MP4 recording STARTED' : 'Vision: Paused & MP4 saved (Standby)',
                msg.v === 1 ? 'success' : 'info'
              )
            }
            if (msg.ps !== p.personStage) {
              p.personStage = msg.ps || null
              const coords = Array.isArray(msg.p) ? ` (${msg.p[0].toFixed(6)}, ${msg.p[1].toFixed(6)})` : ''
              if (msg.ps === 'nav') {
                pushLog(`Person detected${coords} — navigating to coordinate to perform yaw rotation`, 'warn')
              } else if (msg.ps === 'yaw') {
                pushLog(`Yaw rotation started${coords}`, 'warn')
              } else if (msg.ps === 'done') {
                pushLog('Yaw rotation over and moving on to remaining waypoints', 'success')
              }
            }
            break
          }
          case 'ack':
            setAck(msg)
            pushLog(
              msg.ok
                ? `Mission ACK from Pi: ${msg.count} waypoints (CRC 0x${msg.crc?.toString(16).toUpperCase()})`
                : 'Mission NACK / Rejected by Pi!',
              msg.ok ? 'success' : 'error'
            )
            if (!msg.ok) {
              triggerFailsafe('Mission Rejected (NACK)', 'Pi rejected mission upload due to CRC/format error', 'warn')
            }
            break
          case 'gps':
            setGps(msg)
            break
          case 'sys_status':
            setSysStatus(msg)
            break
          case 'attitude':
            setAttitude(msg)
            break
          case 'radio':
            setRadio(msg)
            break
          case 'link_stats': {
            setLinkStats(msg)
            const p = prevRef.current
            if (p.piOnline === true && msg.pi_online === false) {
              pushLog('Pi ↔ GCS link lost!', 'error')
              triggerFailsafe('Pi ↔ GCS Link Lost', 'No autonomy status packets from Raspberry Pi (>3.5s)', 'warn')
            } else if (p.piOnline !== true && msg.pi_online === true) {
              pushLog('Pi ↔ GCS link online', 'success')
            }
            p.piOnline = msg.pi_online

            const hbLost = msg.hb_age != null && msg.hb_age > 3.5
            if (hbLost && !p.hbLost) {
              p.hbLost = true
              pushLog(`Flight Controller heartbeat lost (${msg.hb_age}s ago)`, 'error')
              triggerFailsafe('FC Heartbeat Lost', `No heartbeat from Cube/Pixhawk for ${msg.hb_age}s`, 'critical')
            } else if (!hbLost && p.hbLost) {
              p.hbLost = false
              pushLog('Flight Controller heartbeat restored', 'success')
            }
            break
          }
          case 'pong':
            setPong(msg)
            pushLog(`Pi Ping RTT = ${msg.rtt_ms} ms`, 'success')
            break
          case 'statustext': {
            const isFs = msg.severity <= 3 || FC_FAILSAFE_TEXT_RE.test(msg.text)
            pushLog(`[FC] ${msg.text}`, isFs ? 'error' : 'info')
            if (isFs) {
              triggerFailsafe('Flight Controller Failsafe / Alert', msg.text, msg.severity <= 2 ? 'critical' : 'warn')
            }
            break
          }
          default:
            break
        }
      }
    }
    connect()
    return () => { closed = true; clearTimeout(retry); wsRef.current?.close() }
  }, [url, pushLog, triggerFailsafe])

  const send = useCallback((obj) => {
    const ws = wsRef.current
    if (ws && ws.readyState === WebSocket.OPEN) {
      ws.send(JSON.stringify(obj))
      return true
    }
    return false
  }, [])

  const sendPing = useCallback(() => {
    return send({ kind: 'ping' })
  }, [send])

  return {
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
  }
}
