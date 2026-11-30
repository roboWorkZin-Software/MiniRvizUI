import { useEffect, useMemo, useRef } from 'react'
import { decodeRosCompressedImage, decodeRosRgbImage } from '../ros/RosImage.js'

export default function CameraImagePreview({ image }) {
  const canvasRef = useRef(null)
  const compressed = useMemo(
    () => image?.format ? decodeRosCompressedImage(image) : null,
    [image],
  )
  const decoded = useMemo(
    () => image && !image.format ? decodeRosRgbImage(image) : null,
    [image],
  )
  useEffect(() => {
    const canvas = canvasRef.current
    if (!canvas || !decoded || decoded.error) return

    canvas.width = decoded.width
    canvas.height = decoded.height
    const context = canvas.getContext('2d')
    if (!context) return
    const frame = context.createImageData(decoded.width, decoded.height)
    frame.data.set(decoded.pixels)
    context.putImageData(frame, 0, 0)
  }, [decoded])

  return (
    <div className="camera-image-preview">
      {compressed?.src ? (
        <div className="camera-image-frame">
          <img
            src={compressed.src}
            alt="Live RGB camera image"
            className="camera-image-source"
          />
        </div>
      ) : image && !image.format ? (
        <canvas ref={canvasRef} aria-label="Live RGB camera image" />
      ) : !image ? (
        <p className="sensor-empty">Waiting for RGB image data.</p>
      ) : null}
      {compressed?.error && <p className="camera-image-error" role="status">{compressed.error}</p>}
      {decoded?.error && <p className="camera-image-error" role="status">{decoded.error}</p>}
    </div>
  )
}
