import { useEffect, useRef } from 'react'
import { isValidLaserRange } from '../ros/RosMessages.js'

export default function LidarScanChart({
  scan,
  label = 'Latest actual LiDAR ranges plotted by scan index',
}) {
  const canvasRef = useRef(null)

  useEffect(() => {
    const canvas = canvasRef.current
    if (!canvas) return undefined

    const draw = () => {
      const { width, height } = canvas.getBoundingClientRect()
      if (!width || !height) return
      const ratio = window.devicePixelRatio || 1
      canvas.width = Math.round(width * ratio)
      canvas.height = Math.round(height * ratio)
      const context = canvas.getContext('2d')
      context.setTransform(ratio, 0, 0, ratio, 0, 0)
      context.clearRect(0, 0, width, height)
      context.fillStyle = '#0c1418'
      context.fillRect(0, 0, width, height)

      const ranges = scan?.ranges
      if (!ranges?.length) {
        context.fillStyle = '#819096'
        context.font = '11px ui-sans-serif, system-ui, sans-serif'
        context.textAlign = 'center'
        context.fillText('Waiting for LiDAR measurements.', width / 2, height / 2)
        return
      }

      const left = 42
      const right = width - 12
      const top = 14
      const bottom = height - 24
      const minimum = Number.isFinite(scan.rangeMin) ? scan.rangeMin : 0
      const maximum = Number.isFinite(scan.rangeMax) && scan.rangeMax > minimum ? scan.rangeMax : minimum + 1
      context.strokeStyle = '#607076'
      context.lineWidth = 1
      context.beginPath()
      context.moveTo(left, top)
      context.lineTo(left, bottom)
      context.lineTo(right, bottom)
      context.stroke()

      context.fillStyle = '#819096'
      context.font = '9px ui-monospace, monospace'
      context.textAlign = 'right'
      context.fillText(`${maximum.toFixed(1)} m`, left - 6, top + 3)
      context.fillText(`${minimum.toFixed(1)} m`, left - 6, bottom)
      context.textAlign = 'left'
      context.fillText('0', left, height - 7)
      context.textAlign = 'right'
      context.fillText(String(ranges.length - 1), right, height - 7)

      context.strokeStyle = '#59c7df'
      context.lineWidth = 1.4
      context.beginPath()
      let drawing = false
      ranges.forEach((value, index) => {
        const range = Number(value)
        if (!isValidLaserRange(range, minimum, maximum)) {
          drawing = false
          return
        }
        const x = left + index / Math.max(1, ranges.length - 1) * (right - left)
        const y = bottom - (range - minimum) / (maximum - minimum) * (bottom - top)
        if (!drawing) context.moveTo(x, y)
        else context.lineTo(x, y)
        drawing = true
      })
      context.stroke()
    }

    const observer = new ResizeObserver(draw)
    observer.observe(canvas)
    draw()
    return () => observer.disconnect()
  }, [scan])

  return <canvas ref={canvasRef} className="lidar-scan-chart" aria-label={label} />
}
