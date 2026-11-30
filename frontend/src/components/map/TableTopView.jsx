import { worldPoseToScreenMatrix } from '../../utils/coordinateUtils.js'
import { tabletopIsEstimated } from './DetectionLayer.js'

function isValidTable(detection) {
  return (detection?.rectangleValid === true || detection?.source === 'occupancy_map')
    && detection.classification === 'Possible Table'
    && Number.isFinite(detection.x)
    && Number.isFinite(detection.y)
    && Number.isFinite(detection.length)
    && detection.length > 0
    && Number.isFinite(detection.width)
    && detection.width > 0
    && Number.isFinite(detection.orientation)
}

export default function TableTopView({
  detection,
  selected = false,
  viewport = {},
}) {
  if (!isValidTable(detection)) return null

  const matrix = worldPoseToScreenMatrix({
    x: detection.x,
    y: detection.y,
    yaw: detection.orientation,
  }, viewport)
  if (!matrix) return null

  const { length, width } = detection
  const mapCandidate = detection.source === 'occupancy_map'
  const halfX = (mapCandidate ? width : length) / 2
  const halfY = (mapCandidate ? length : width) / 2
  const radius = Math.min(0.055, length * 0.08, width * 0.08)
  const inset = Math.min(0.045, length * 0.08, width * 0.12)
  const estimated = tabletopIsEstimated(detection)
  const showLegs = Math.min(length, width) * viewport.scale >= 28
  const legSize = Math.min(0.055, Math.min(length, width) * 0.1)
  const legInset = legSize * 1.6
  const outlineColor = selected ? '#bcffca' : '#42f078'
  const corners = [
    [-halfX + legInset - legSize / 2, -halfY + legInset - legSize / 2],
    [halfX - legInset - legSize / 2, -halfY + legInset - legSize / 2],
    [halfX - legInset - legSize / 2, halfY - legInset - legSize / 2],
    [-halfX + legInset - legSize / 2, halfY - legInset - legSize / 2],
  ]

  return (
    <g
      transform={`matrix(${matrix.join(' ')})`}
      data-detection-id={detection.id}
      aria-label={`Table ${detection.id}${estimated ? ', estimated tabletop' : ''}`}
    >
      <title>
        {`Table ${detection.id} · ${(mapCandidate ? width : length).toFixed(2)} × ${(mapCandidate ? length : width).toFixed(2)} m${estimated ? ' · estimated footprint' : ''}`}
      </title>
      <rect
        x={-halfX}
        y={-halfY}
        width={mapCandidate ? width : length}
        height={mapCandidate ? length : width}
        rx={radius}
        fill="#a58a61"
        fillOpacity={estimated ? 0.34 : 0.52}
        stroke={outlineColor}
        strokeWidth={selected ? 2.5 : 1.5}
        strokeDasharray={estimated ? '7 5' : undefined}
        vectorEffect="non-scaling-stroke"
      />
      {length > inset * 2 && width > inset * 2 && (
        <rect
          x={-halfX + inset}
          y={-halfY + inset}
          width={(mapCandidate ? width : length) - inset * 2}
          height={(mapCandidate ? length : width) - inset * 2}
          rx={Math.max(0, radius - inset)}
          fill="none"
          stroke="#e8d8ba"
          strokeOpacity="0.7"
          strokeWidth="0.8"
          vectorEffect="non-scaling-stroke"
          pointerEvents="none"
        />
      )}
      {showLegs && corners.map(([x, y], index) => (
        <rect
          key={`${detection.id}-leg-${index}`}
          x={x}
          y={y}
          width={legSize}
          height={legSize}
          rx={legSize * 0.18}
          fill="#4a4236"
          stroke="#d8c8a9"
          strokeWidth="0.7"
          vectorEffect="non-scaling-stroke"
          pointerEvents="none"
        />
      ))}
    </g>
  )
}
