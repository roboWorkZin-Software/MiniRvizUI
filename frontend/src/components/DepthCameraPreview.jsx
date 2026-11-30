import { useRef, useState } from 'react'
import { mapClickToDepthPixel } from '../ros/cameraDepth.js'
import { decodeRosCompressedImage } from '../ros/RosImage.js'

const MEASUREMENT_RADIUS = 3

export default function DepthCameraPreview({
  image,
  width,
  height,
  onMeasure,
}) {
  const [measurement, setMeasurement] = useState(null)
  const [pending, setPending] = useState(false)
  const [error, setError] = useState('')
  const requestId = useRef(0)
  const compressed = image?.format ? decodeRosCompressedImage(image) : null
  const scaleDescription = typeof image?.format === 'string'
    ? image.format.split(';').slice(1).map((part) => part.trim()).filter(Boolean).join(' · ')
    : ''

  async function measureAtClick(event) {
    if (!image?.header || !onMeasure) return
    const pixel = mapClickToDepthPixel(event, width, height)
    if (!pixel) return

    const currentRequestId = requestId.current + 1
    requestId.current = currentRequestId
    setPending(true)
    setError('')
    setMeasurement({ ...pixel, result: null })
    try {
      const result = await onMeasure({
        ...pixel,
        radius: MEASUREMENT_RADIUS,
        image_header: image.header,
      })
      if (requestId.current !== currentRequestId) return
      setMeasurement({ ...pixel, result })
      if (!result.success) setError(result.message || 'No valid depth was measured.')
    } catch (measureError) {
      if (requestId.current === currentRequestId) {
        setError(measureError.message || 'Depth measurement failed.')
      }
    } finally {
      if (requestId.current === currentRequestId) setPending(false)
    }
  }

  return (
    <div className="camera-image-preview depth-camera-preview">
      {compressed?.src ? (
        <img
          src={compressed.src}
          alt="Live colorized depth image. Click a pixel to measure distance."
          className="camera-image-source depth-image-source"
          onClick={measureAtClick}
        />
      ) : !image ? (
        <p className="sensor-empty">Waiting for the depth visualization stream.</p>
      ) : (
        <p className="camera-image-error" role="status">
          {compressed?.error || 'Depth visualization is unavailable.'}
        </p>
      )}
      {scaleDescription && <p className="depth-scale-legend">{scaleDescription}</p>}
      <p className="depth-measurement-hint">
        Click the depth image to measure the median valid depth in a 7×7-pixel neighborhood.
      </p>
      {pending && <p className="depth-measurement-status" role="status">Measuring selected depth frame…</p>}
      {error && <p className="camera-image-error" role="alert">{error}</p>}
      {measurement?.result?.success && (
        <dl className="depth-measurement" aria-live="polite">
          <div><dt>Selected pixel</dt><dd>({measurement.u}, {measurement.v})</dd></div>
          <div><dt>Camera-axis depth (Z)</dt><dd>{measurement.result.depth_z_m.toFixed(2)} m</dd></div>
          <div>
            <dt>Euclidean range from camera</dt>
            <dd>{measurement.result.range_valid
              ? `${measurement.result.range_m.toFixed(2)} m`
              : 'Unavailable without matching camera intrinsics'}
            </dd>
          </div>
          <div><dt>Valid pixels used</dt><dd>{measurement.result.valid_pixel_count}</dd></div>
        </dl>
      )}
      <p className="depth-measurement-note">
        Point measurement only; it does not estimate an object’s full dimensions.
      </p>
    </div>
  )
}
