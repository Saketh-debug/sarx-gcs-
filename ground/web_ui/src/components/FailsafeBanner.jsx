export default function FailsafeBanner({ failsafes, onDismiss, onClearAll }) {
  if (!failsafes || failsafes.length === 0) return null

  return (
    <div className="failsafe-banner-stack" role="alert">
      {failsafes.map((fs) => (
        <div key={fs.id} className={`failsafe-banner ${fs.level || 'critical'}`}>
          <div className="failsafe-content">
            <span className="failsafe-icon">⚠️</span>
            <div className="failsafe-text">
              <strong>FAILSAFE TRIGGERED: {fs.title}</strong>
              <span>{fs.detail}</span>
              <small>at {fs.time}</small>
            </div>
          </div>
          <div className="failsafe-actions">
            {failsafes.length > 1 && (
              <button className="btn small ghost" style={{ marginTop: 0 }} onClick={onClearAll}>
                Dismiss all
              </button>
            )}
            <button className="btn small" onClick={() => onDismiss(fs.id)}>
              Dismiss
            </button>
          </div>
        </div>
      ))}
    </div>
  )
}
