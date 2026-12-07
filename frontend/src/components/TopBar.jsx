import { ChevronRight, Settings2 } from 'lucide-react'

export default function TopBar({ connectionState, activeSection, onSettings }) {
  const connected = connectionState === 'connected'
  return (
    <header className="topbar">
      <div className="breadcrumb">Pengro Mini-RViz <ChevronRight size={13} /><strong>{activeSection}</strong></div>
      <div className="topbar-right">
        <span className="connection-badge">
          <span className={`status-dot ${connected ? 'connected' : connectionState === 'error' ? 'error' : ''}`} />
          {connected ? 'ROS connected' : connectionState === 'connecting' ? 'Connecting…' : 'ROS disconnected'}
        </span>
        <button type="button" className="map-tool topbar-icon" aria-label="Connection settings" onClick={onSettings}><Settings2 size={16} /></button>
      </div>
    </header>
  )
}
