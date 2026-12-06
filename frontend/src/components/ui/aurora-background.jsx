import { useMemo } from 'react'
import { motion, useReducedMotion } from 'framer-motion'
import './aurora-background.css'

function starValue(index, seed) {
  const value = Math.sin((index + 1) * 12.9898 + seed * 78.233) * 43758.5453
  return value - Math.floor(value)
}

export default function AuroraBackground({
  className = '',
  children,
  starCount = 50,
  gradientColors = [
    'var(--aurora-color1, rgba(168,85,247,0.2))',
    'var(--aurora-color2, rgba(79,70,229,0.2))',
  ],
  pulseDuration = 10,
  ariaLabel = 'Animated aurora background',
}) {
  const [colorA, colorB] = gradientColors
  const prefersReducedMotion = useReducedMotion()
  const stars = useMemo(
    () => Array.from({ length: Math.max(0, Math.floor(starCount)) }, (_, index) => ({
      x: starValue(index, 1) * 100,
      y: starValue(index, 2) * 100,
      duration: starValue(index, 3) * 3 + 2,
      peakOpacity: starValue(index, 4) * 0.8,
      delay: starValue(index, 5) * 5,
    })),
    [starCount],
  )

  return (
    <div
      role="img"
      aria-label={ariaLabel}
      className={`aurora-background ${className}`}
    >
      <div className="aurora-layers" aria-hidden="true">
        <div
          className="aurora-gradients"
          style={{
            backgroundImage: `
              radial-gradient(circle, ${colorA} 0%, transparent 80%),
              radial-gradient(circle, ${colorB} 0%, transparent 80%)
            `,
            animationDuration: `${pulseDuration}s`,
          }}
        />
        <motion.div
          className="aurora-blobs"
          initial={prefersReducedMotion ? false : { opacity: 0 }}
          animate={{ opacity: 1 }}
          transition={{ duration: 1, ease: 'easeInOut' }}
        >
          <motion.div
            className="aurora-blob aurora-blob-purple"
            animate={prefersReducedMotion ? undefined : {
              x: [-50, 50, -50],
              y: [-20, 20, -20],
              scale: [1, 1.2, 1],
            }}
            transition={{
              duration: 30,
              repeat: Infinity,
              repeatType: 'mirror',
              ease: 'easeInOut',
            }}
          />
          <motion.div
            className="aurora-blob aurora-blob-fuchsia"
            animate={prefersReducedMotion ? undefined : {
              x: [50, -50, 50],
              y: [20, -20, 20],
              scale: [1, 1.3, 1],
            }}
            transition={{
              duration: 40,
              repeat: Infinity,
              repeatType: 'mirror',
              ease: 'easeInOut',
            }}
          />
          <motion.div
            className="aurora-blob aurora-blob-indigo"
            animate={prefersReducedMotion ? undefined : {
              x: [20, -20, 20],
              y: [-30, 30, -30],
              rotate: [0, 360, 0],
            }}
            transition={{
              duration: 50,
              repeat: Infinity,
              repeatType: 'mirror',
              ease: 'easeInOut',
            }}
          />
        </motion.div>
        {stars.map((star, index) => (
          <motion.div
            key={index}
            className="aurora-star"
            style={{ left: `${star.x}%`, top: `${star.y}%` }}
            initial={{ opacity: 0 }}
            animate={prefersReducedMotion
              ? { opacity: star.peakOpacity }
              : { opacity: [0, star.peakOpacity, 0] }}
            transition={{
              duration: star.duration,
              repeat: Infinity,
              delay: star.delay,
            }}
          />
        ))}
      </div>
      {children && <div className="aurora-foreground">{children}</div>}
    </div>
  )
}
