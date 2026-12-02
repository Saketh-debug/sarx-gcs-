export default function PersonDetectPopup({ stage, coords, onDismiss }) {
  if (!stage) return null

  const config = {
    nav: {
      badge: 'PERSON DETECTED',
      color: '#e67e22',
      title: 'Person is detected, now navigating to that coordinate to perform a yaw rotation',
      detail: coords
        ? `Navigating to (${coords[0].toFixed(6)}, ${coords[1].toFixed(6)}) at current waypoint altitude…`
        : 'Navigating to detected person coordinate…',
    },
    yaw: {
      badge: '360° SIGNAL',
      color: '#2d6cdf',
      title: 'Yaw rotation started',
      detail: coords
        ? `Holding at (${coords[0].toFixed(6)}, ${coords[1].toFixed(6)}) and performing 360° yaw rotation…`
        : 'Performing 360° yaw rotation…',
    },
    done: {
      badge: 'RESUMING MISSION',
      color: '#4caf50',
      title: 'Yaw rotation over and moving on',
      detail: '360° yaw signal complete. Resuming flight to remaining waypoints.',
    },
  }[stage]

  if (!config) return null

  return (
    <div className="person-popup-backdrop" role="dialog" aria-modal="true">
      <div className="person-popup" style={{ borderTop: `4px solid ${config.color}` }}>
        <div className="person-popup-badge" style={{ background: config.color }}>
          {config.badge}
        </div>
        <h2 className="person-popup-title">{config.title}</h2>
        <p className="person-popup-detail">{config.detail}</p>
        <div className="person-popup-actions">
          <button className="btn primary small" onClick={onDismiss}>
            Dismiss
          </button>
        </div>
      </div>
    </div>
  )
}
