import FloatingNav from './ui/floating-nav.jsx'

export default function Sidebar({
  activeSection,
  onNavigate,
}) {
  return (
    <aside className="sidebar app-navbar pengro-sidebar" aria-label="Application sidebar">
      <FloatingNav activeSection={activeSection} onNavigate={onNavigate} />
    </aside>
  )
}
