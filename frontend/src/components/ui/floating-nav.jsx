import { useLayoutEffect, useRef, useState } from 'react'
import { motion, useReducedMotion } from 'framer-motion'
import {
  Compass,
  LayoutDashboard,
  Map,
  Radio,
  Workflow,
} from 'lucide-react'
import './floating-nav.css'

const items = [
  { section: 'Dashboard', label: 'Overview', icon: LayoutDashboard },
  { section: 'Map', label: 'Mapping', icon: Map },
  { section: 'Sensors', label: 'Sensors', icon: Radio },
  { section: 'Navigation', label: 'Navigation', icon: Compass },
  { section: 'Robot Workflow Builder', label: 'Workflows', icon: Workflow },
]

export default function FloatingNav({ activeSection, onNavigate }) {
  const [indicator, setIndicator] = useState({ width: 0, left: 0 })
  const viewportRef = useRef(null)
  const trackRef = useRef(null)
  const buttonRefs = useRef([])
  const reduceMotion = useReducedMotion()
  const activeIndex = items.findIndex(({ section }) => section === activeSection)

  useLayoutEffect(() => {
    const updateIndicator = () => {
      const activeButton = buttonRefs.current[activeIndex]
      const viewport = viewportRef.current
      const track = trackRef.current
      if (!activeButton || !track || !viewport) return

      const buttonRect = activeButton.getBoundingClientRect()
      const trackRect = track.getBoundingClientRect()
      const targetScroll = Math.max(
        0,
        Math.min(
          activeButton.offsetLeft - (viewport.clientWidth - activeButton.offsetWidth) / 2,
          viewport.scrollWidth - viewport.clientWidth,
        ),
      )
      if (Math.abs(viewport.scrollLeft - targetScroll) > 1) {
        viewport.scrollTo({ left: targetScroll, behavior: reduceMotion ? 'auto' : 'smooth' })
      }
      setIndicator({
        width: buttonRect.width,
        left: buttonRect.left - trackRect.left,
      })
    }

    updateIndicator()
    window.addEventListener('resize', updateIndicator)
    const observer = typeof ResizeObserver === 'undefined'
      ? null
      : new ResizeObserver(updateIndicator)
    if (trackRef.current) observer?.observe(trackRef.current)
    return () => {
      window.removeEventListener('resize', updateIndicator)
      observer?.disconnect()
    }
  }, [activeIndex, reduceMotion])

  return (
    <nav className="floating-nav pengro-sidebar-nav" aria-label="Workspace navigation">
      <div className="floating-nav-viewport" ref={viewportRef}>
        <div className="floating-nav-track" ref={trackRef}>
          <motion.div
            className="floating-nav-indicator"
            aria-hidden="true"
            animate={{ width: indicator.width, x: indicator.left }}
            transition={reduceMotion
              ? { duration: 0.01 }
              : { type: 'spring', stiffness: 520, damping: 42, mass: 0.6 }}
          />
          {items.map(({ section, label, icon: Icon }, index) => (
            <button
              key={section}
              ref={(element) => { buttonRefs.current[index] = element }}
              type="button"
              className={`floating-nav-item ${activeSection === section ? 'active' : ''}`}
              aria-current={activeSection === section ? 'page' : undefined}
              onClick={() => onNavigate(section)}
            >
              <Icon size={20} strokeWidth={1.8} aria-hidden="true" />
              <span>{label}</span>
            </button>
          ))}
        </div>
      </div>
    </nav>
  )
}
