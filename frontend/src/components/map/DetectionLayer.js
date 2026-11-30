import { drawLabel } from './drawingUtils.js'

const DETECTION_STYLES = {
  'Possible Table': {
    stroke: '#42f078',
  },
  'Rectangular Object': {
    fill: '#397a8e66',
    stroke: '#65c8d8',
  },
}

const GENERIC_RECTANGLE_STYLE = {
  fill: '#397a8e66',
  stroke: '#65c8d8',
}

function formatMeters(value) {
  return Number.isFinite(value) ? `${value.toFixed(2)} m` : '—'
}

function formatEstimatedMeters(value, estimated) {
  return `${estimated && Number.isFinite(value) ? '~' : ''}${formatMeters(value)}`
}

function validBoundary(detection) {
  return Array.isArray(detection.boundary)
    && detection.boundary.length >= 2
    && detection.boundary.every((point) => Number.isFinite(point.x) && Number.isFinite(point.y))
}

function uniqueBoundaryPoints(boundary) {
  const points = [...boundary]
  if (points.length > 1
    && points[0].x === points.at(-1).x
    && points[0].y === points.at(-1).y) {
    points.pop()
  }
  return points
}

function rectangleCorners(detection) {
  if (![detection.x, detection.y, detection.length, detection.width, detection.orientation]
    .every(Number.isFinite)
    || detection.length <= 0
    || detection.width <= 0) return null

  const cosine = Math.cos(detection.orientation)
  const sine = Math.sin(detection.orientation)
  return [
    [-detection.length / 2, -detection.width / 2],
    [detection.length / 2, -detection.width / 2],
    [detection.length / 2, detection.width / 2],
    [-detection.length / 2, detection.width / 2],
  ].map(([localX, localY]) => ({
    x: detection.x + localX * cosine - localY * sine,
    y: detection.y + localX * sine + localY * cosine,
  }))
}

function detectedObjectGeometry(detection) {
  if (detection.rectangleValid !== true) return null
  const observedBoundary = validBoundary(detection)
    ? uniqueBoundaryPoints(detection.boundary)
    : []
  const partial = detection.geometryStatus === 'PARTIALLY_VALIDATED'
  const hasCompleteBoundary = !partial
    && observedBoundary.length >= 4
    && (
      observedBoundary.length === 4
      || detection.boundaryClosed
      || detection.geometryStatus === 'FULLY_VALIDATED'
    )
  if (hasCompleteBoundary) {
    return { footprint: observedBoundary, observedBoundary, estimated: false }
  }

  return {
    footprint: rectangleCorners(detection),
    observedBoundary,
    estimated: true,
  }
}

function getDetectionStyle(detection) {
  return detection.classification === 'Possible Table'
    ? DETECTION_STYLES['Possible Table']
    : DETECTION_STYLES['Rectangular Object'] || GENERIC_RECTANGLE_STYLE
}

export function tabletopIsEstimated(detection) {
  return detection.geometryStatus !== 'FULLY_VALIDATED'
    || detection.dimensionsEstimated
    || detection.positionEstimated
    || detection.perimeterEstimated
}

export function drawDetectedObjectFills(ctx, detections) {
  for (const detection of detections) {
    if (detection.classification === 'Possible Table') continue
    const geometry = detectedObjectGeometry(detection)
    if (!geometry?.footprint || geometry.footprint.length < 3) continue
    const style = getDetectionStyle(detection)
    ctx.save()
    ctx.beginPath()
    ctx.moveTo(geometry.footprint[0].x, geometry.footprint[0].y)
    for (const point of geometry.footprint.slice(1)) ctx.lineTo(point.x, point.y)
    ctx.closePath()
    ctx.fillStyle = style.fill
    ctx.fill()
    ctx.restore()
  }
}

function boundaryBounds(boundary) {
  return boundary.reduce((bounds, point) => ({
    minX: Math.min(bounds.minX, point.x),
    maxX: Math.max(bounds.maxX, point.x),
    minY: Math.min(bounds.minY, point.y),
    maxY: Math.max(bounds.maxY, point.y),
  }), {
    minX: Infinity,
    maxX: -Infinity,
    minY: Infinity,
    maxY: -Infinity,
  })
}

function detectionBounds(detection) {
  const geometry = detectedObjectGeometry(detection)
  const points = [
    ...(geometry?.footprint || []),
    ...(geometry?.observedBoundary || []),
    ...(detection.classification === 'Possible Table' ? rectangleCorners(detection) || [] : []),
  ]
  return boundaryBounds(points)
}

function getLabelLines(detection, geometry) {
  const identity = detection.classification === 'Possible Table'
    ? `TABLE · ${detection.id} · Possible Table`
    : `${detection.id} · ${detection.classification || 'Unclassified'}`
  const unknownTableGeometry = detection.classification === 'Possible Table'
    && detection.geometryStatus !== 'FULLY_VALIDATED'
  const dimensionsEstimated = detection.dimensionsEstimated || unknownTableGeometry
  const lines = [
    identity,
    `L ${formatEstimatedMeters(detection.length, dimensionsEstimated)}`
      + ` · W ${formatEstimatedMeters(detection.width, dimensionsEstimated)}`
      + ` · P ${formatEstimatedMeters(detection.perimeter, detection.perimeterEstimated || dimensionsEstimated)}`,
  ]
  if (detection.classification === 'Possible Table'
    && Number.isFinite(detection.distanceMeters)) {
    lines.push(`D ${detection.distanceMeters.toFixed(2)} m`)
  }
  if (detection.classification === 'Possible Table' && tabletopIsEstimated(detection)) {
    lines.push(detection.geometryStatus === 'PARTIALLY_VALIDATED'
      ? 'PARTIAL · ESTIMATED TABLETOP'
      : 'ESTIMATED TABLETOP')
  } else if (detection.geometryStatus === 'PARTIALLY_VALIDATED') {
    lines.push('PARTIAL · ESTIMATED FOOTPRINT')
  } else if (geometry?.estimated) {
    lines.push('ESTIMATED FOOTPRINT')
  }
  if (Number.isFinite(detection.geometryConfidence)) {
    lines.push(`CONF ${detection.geometryConfidence.toFixed(2)}`)
  }
  return lines
}

function rectanglesOverlap(first, second) {
  return first.left < second.right
    && first.right > second.left
    && first.bottom < second.top
    && first.top > second.bottom
}

function getLabelPlacement(
  detection,
  side,
  lines,
  occupied,
  objectObstacles,
  referencePoint,
) {
  const bounds = detectionBounds(detection)
  const fontSize = 0.12
  const lineGap = 0.16
  const width = Math.max(...lines.map((line) => line.length * fontSize * 0.52))
  const height = fontSize + (lines.length - 1) * lineGap
  const clearance = 0.16
  const centerX = (bounds.minX + bounds.maxX) / 2
  const centerY = (bounds.minY + bounds.maxY) / 2
  const center = {
    top: { x: centerX, y: bounds.maxY + clearance + height / 2 },
    right: { x: bounds.maxX + clearance + width / 2, y: centerY },
    bottom: { x: centerX, y: bounds.minY - clearance - height / 2 },
    left: { x: bounds.minX - clearance - width / 2, y: centerY },
  }[side]
  const rectangle = {
    left: center.x - width / 2,
    right: center.x + width / 2,
    bottom: center.y - height / 2,
    top: center.y + height / 2,
  }

  if (referencePoint && rectanglesOverlap(rectangle, {
    left: referencePoint.x - 0.3,
    right: referencePoint.x + 0.3,
    bottom: referencePoint.y - 0.3,
    top: referencePoint.y + 0.3,
  })) return null
  if (occupied.some((other) => rectanglesOverlap(rectangle, other))) return null
  if (objectObstacles.some((other) => rectanglesOverlap(rectangle, {
    left: other.left - 0.08,
    right: other.right + 0.08,
    bottom: other.bottom - 0.08,
    top: other.top + 0.08,
  }))) return null
  return { ...center, fontSize, lineGap, rectangle }
}

function preferredLabelSide(detection, referencePoint) {
  if (!referencePoint) return 'top'
  const dx = detection.x - referencePoint.x
  const dy = detection.y - referencePoint.y
  if (Math.hypot(dx, dy) < 0.1) return 'top'
  if (Math.abs(dx) > Math.abs(dy)) return dx > 0 ? 'right' : 'left'
  return dy > 0 ? 'top' : 'bottom'
}

export function drawDetectedObjects(
  ctx,
  detections,
  selectedId = null,
  { pixelScale = 1, referencePoint = null } = {},
) {
  const occupiedLabels = []
  const sides = ['top', 'right', 'bottom', 'left']
  for (const detection of detections) {
    const geometry = detectedObjectGeometry(detection)
    if (!geometry) continue
    const objectObstacles = detections
      .filter((other) => other !== detection && detectedObjectGeometry(other))
      .map(detectionBounds)

    const style = getDetectionStyle(detection)
    const selected = detection.id === selectedId
    if (geometry.footprint?.length >= 3) {
      ctx.save()
      ctx.beginPath()
      ctx.moveTo(geometry.footprint[0].x, geometry.footprint[0].y)
      for (const point of geometry.footprint.slice(1)) ctx.lineTo(point.x, point.y)
      ctx.closePath()
      ctx.strokeStyle = style.stroke
      ctx.lineWidth = (selected ? 3 : 2) / Math.max(pixelScale, 1)
      ctx.setLineDash(geometry.estimated
        ? [6 / Math.max(pixelScale, 1), 4 / Math.max(pixelScale, 1)]
        : [])
      ctx.stroke()
      ctx.restore()
    }

    if (geometry.estimated && geometry.observedBoundary.length >= 2) {
      ctx.save()
      ctx.beginPath()
      ctx.moveTo(geometry.observedBoundary[0].x, geometry.observedBoundary[0].y)
      for (const point of geometry.observedBoundary.slice(1)) ctx.lineTo(point.x, point.y)
      ctx.strokeStyle = style.stroke
      ctx.lineWidth = (selected ? 3 : 2) / Math.max(pixelScale, 1)
      ctx.setLineDash([])
      ctx.stroke()
      ctx.restore()
    }

    const lines = getLabelLines(detection, geometry)
    const preferred = preferredLabelSide(detection, referencePoint)
    const preferredIndex = sides.indexOf(preferred)
    const orderedSides = [...sides.slice(preferredIndex), ...sides.slice(0, preferredIndex)]
    let placement = null
    for (const side of orderedSides) {
      placement = getLabelPlacement(
        detection,
        side,
        lines,
        occupiedLabels,
        objectObstacles,
        referencePoint,
      )
      if (placement) break
    }
    if (!placement) continue
    occupiedLabels.push(placement.rectangle)
    const startY = placement.y + ((lines.length - 1) * placement.lineGap) / 2
    for (let index = 0; index < lines.length; index += 1) {
      drawLabel(ctx, lines[index], placement.x, startY - index * placement.lineGap, {
        color: style.stroke,
        fontSize: placement.fontSize,
        weight: index === 0 ? 700 : 600,
      })
    }
  }
}

export function hitTestDetectedObject(point, detections, tolerance = 0.15) {
  for (const detection of [...detections].reverse()) {
    const geometry = detectedObjectGeometry(detection)
    if (!geometry) continue
    const boundary = geometry.observedBoundary
    if (pointInTabletopFootprint(point, detection)) return detection
    if (geometry.footprint?.length >= 3 && pointInPolygon(point, geometry.footprint)) {
      return detection
    }
    if (boundary.length < 2) continue

    const segmentCount = detection.boundaryClosed && !geometry.estimated
      ? boundary.length
      : boundary.length - 1
    for (let index = 0; index < segmentCount; index += 1) {
      const start = boundary[index]
      const end = boundary[(index + 1) % boundary.length]
      if (distanceToSegment(point, start, end) <= tolerance) return detection
    }
  }
  return null
}

function pointInTabletopFootprint(point, detection) {
  if (detection.rectangleValid !== true
    || detection.classification !== 'Possible Table'
    || !Number.isFinite(detection.x)
    || !Number.isFinite(detection.y)
    || !Number.isFinite(detection.length) || detection.length <= 0
    || !Number.isFinite(detection.width) || detection.width <= 0
    || !Number.isFinite(detection.orientation)) return false

  const deltaX = point.x - detection.x
  const deltaY = point.y - detection.y
  const cosine = Math.cos(detection.orientation)
  const sine = Math.sin(detection.orientation)
  const localX = deltaX * cosine + deltaY * sine
  const localY = -deltaX * sine + deltaY * cosine
  return Math.abs(localX) <= detection.length / 2
    && Math.abs(localY) <= detection.width / 2
}

function pointInPolygon(point, polygon) {
  let inside = false
  for (let index = 0, previous = polygon.length - 1;
    index < polygon.length;
    previous = index, index += 1) {
    const currentPoint = polygon[index]
    const previousPoint = polygon[previous]
    const crosses = (currentPoint.y > point.y) !== (previousPoint.y > point.y)
      && point.x < (previousPoint.x - currentPoint.x)
        * (point.y - currentPoint.y)
        / (previousPoint.y - currentPoint.y)
        + currentPoint.x
    if (crosses) inside = !inside
  }
  return inside
}

function distanceToSegment(point, start, end) {
  const deltaX = end.x - start.x
  const deltaY = end.y - start.y
  const lengthSquared = deltaX * deltaX + deltaY * deltaY
  if (lengthSquared === 0) return Math.hypot(point.x - start.x, point.y - start.y)
  const projection = Math.max(0, Math.min(1, (
    (point.x - start.x) * deltaX + (point.y - start.y) * deltaY
  ) / lengthSquared))
  const nearestX = start.x + projection * deltaX
  const nearestY = start.y + projection * deltaY
  return Math.hypot(point.x - nearestX, point.y - nearestY)
}
