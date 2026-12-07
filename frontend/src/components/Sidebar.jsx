import {
  Activity, Camera, Compass, GitBranch, LayoutDashboard, Map, Radio, Settings,
} from 'lucide-react'

const navigation = [
  { label: 'Dashboard', icon: LayoutDashboard },
  { label: 'Map', icon: Map },
  { label: 'Sensors', icon: Camera },
  { label: 'Navigation', icon: Compass },
  { label: 'Robot Workflow Builder', icon: GitBranch },
]

export default function Sidebar({ activeSection, onNavigate, onSettings }) {
  return (
    <aside className="sidebar">
      <div className="brand-lockup">
        <div className="brand-mark"><Activity size={18} strokeWidth={2.2} /></div>
        <div className="brand-copy">
          <div className="brand-title">Pengro Mini-RViz</div>
          <div className="brand-caption">ROS 2 visualization</div>
        </div>
      </div>
      <div className="nav-caption">WORKSPACE</div>
      <nav className="side-nav" aria-label="Main navigation">
        {navigation.map(({ label, icon: Icon }) => (
          <button
            type="button"
            className={`nav-item ${activeSection === label ? 'active' : ''}`}
            key={label}
            aria-label={label}
            aria-current={activeSection === label ? 'page' : undefined}
            onClick={() => onNavigate(label)}
          >
            <Icon size={16} strokeWidth={1.8} />
            <span className="nav-label">{label}</span>
          </button>
        ))}
      </nav>
      <div className="sidebar-bottom">
        <div className="sidebar-connection">
          <Radio size={15} color="#7faaa0" />
          <div className="connection-copy">
            <div className="connection-title">ROS 2 bridge</div>
            <div className="connection-subtitle">Jazzy · rosbridge</div>
          </div>
        </div>
        <div className="sidebar-settings">
          <button type="button" className="nav-item" aria-label="Settings" onClick={onSettings}>
            <Settings size={16} strokeWidth={1.8} /><span className="nav-label">Settings</span>
          </button>
        </div>
      </div>
    </aside>
  )
}
