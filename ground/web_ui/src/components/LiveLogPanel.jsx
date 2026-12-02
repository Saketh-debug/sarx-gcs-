import { useState } from 'react'

export default function LiveLogPanel({ logs, onClear }) {
  const [collapsed, setCollapsed] = useState(false)

  return (
    <div className={`live-log-dock ${collapsed ? 'collapsed' : ''}`}>
      <div className="live-log-header">
        <div style={{ display: 'flex', alignItems: 'center', gap: '8px' }}>
          <span className="live-dot" />
          <h3>Live Log Status ({logs.length})</h3>
        </div>
        <div style={{ display: 'flex', gap: '6px' }}>
          <button className="btn small ghost" style={{ marginTop: 0, padding: '3px 8px', fontSize: '11px' }} onClick={onClear}>
            Clear
          </button>
          <button
            className="btn small"
            style={{ padding: '3px 8px', fontSize: '11px' }}
            onClick={() => setCollapsed((c) => !c)}
          >
            {collapsed ? '▲ Expand' : '▼ Minimize'}
          </button>
        </div>
      </div>
      {!collapsed && (
        <div className="live-log-body">
          {logs.length === 0 ? (
            <p className="empty-log">Waiting for telemetry, FSM status, and link events...</p>
          ) : (
            logs.map((l) => (
              <div key={l.id} className={`log-entry ${l.type}`}>
                <span className="log-time">[{l.time}]</span>
                <span className="log-msg">{l.msg}</span>
              </div>
            ))
          )}
        </div>
      )}
    </div>
  )
}
