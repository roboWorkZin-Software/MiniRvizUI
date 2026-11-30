import {
  buildTransformGraph,
  lookupTransform,
  normalizeMap,
  poseTo2D,
  stampToSeconds,
  transformPoint,
} from '../utils/coordinateUtils.js'

const finite = (value) => Number.isFinite(value) ? value : null

export function robotFromOdometry(message) {
  const pose = poseTo2D(message?.pose?.pose)
  if (!pose) return null
  const linearVelocity = finite(message.twist?.twist?.linear?.x)
  const angularVelocity = finite(message.twist?.twist?.angular?.z)
  return {
    odom: pose,
    linearVelocity,
    angularVelocity,
    linearVelocityAvailable: Number.isFinite(linearVelocity),
    angularVelocityAvailable: Number.isFinite(angularVelocity),
    odomFrame: message.header?.frame_id || 'odom',
    baseFrame: message.child_frame_id || 'base_link',
    stamp: stampToSeconds(message.header?.stamp),
  }
}

export function mapPoseFromLocalization(message, frame = 'map') {
  const pose = poseTo2D(message?.pose?.pose?.pose)
  if (!pose) return null
  return { ...pose, frame: message.header?.frame_id || frame, stamp: stampToSeconds(message.header?.stamp) }
}

export function pathFromMessage(message) {
  return (message?.poses || []).map((stampedPose) => ({
    ...poseTo2D(stampedPose.pose),
    frame: stampedPose.header?.frame_id || message.header?.frame_id || 'map',
    stamp: stampToSeconds(stampedPose.header?.stamp || message.header?.stamp),
  })).filter((pose) => Number.isFinite(pose.x) && Number.isFinite(pose.y))
}

export function isValidLaserRange(value, minRange, maxRange) {
  const range = Number(value)
  return Number.isFinite(range) && range > 0 && range >= minRange && range <= maxRange
}

export function scanToSensorPoints(scan) {
  const ranges = scan?.ranges || []
  const minRange = Number.isFinite(scan?.range_min) ? scan.range_min : 0
  const maxRange = Number.isFinite(scan?.range_max) ? scan.range_max : Infinity
  const angleMin = scan?.angle_min
  const angleIncrement = scan?.angle_increment
  if (!Number.isFinite(angleMin) || !Number.isFinite(angleIncrement)) return []

  const points = []
  for (let index = 0; index < ranges.length; index += 1) {
    const range = Number(ranges[index])
    if (!isValidLaserRange(range, minRange, maxRange)) continue
    const angle = angleMin + index * angleIncrement
    points.push({ x: range * Math.cos(angle), y: range * Math.sin(angle) })
  }
  return points
}

export function scanToFramePoints(scan, targetFrame, tfMessage) {
  const sourceFrame = scan.header?.frame_id || 'laser'
  const transform = lookupTransform(
    buildTransformGraph(tfMessage),
    sourceFrame,
    targetFrame,
  )
  if (!transform) return null
  return scanToSensorPoints(scan).map((point) => transformPoint(point, transform))
}

export function scanToMapPoints(scan, mapFrame, tfMessage) {
  return scanToFramePoints(scan, mapFrame, tfMessage)
}

export function getMapData(message, expectedFrameId = null, requireNonzeroStamp = false) {
  return normalizeMap(message, expectedFrameId, requireNonzeroStamp)
}

export function poseInMap(pose, mapFrame, tfMessage) {
  if (!pose || !Number.isFinite(pose.x) || !Number.isFinite(pose.y)) return null
  const transform = lookupTransform(buildTransformGraph(tfMessage), pose.frame, mapFrame)
  if (!transform) return null
  return { ...transformPoint(pose, transform), yaw: pose.yaw + transform.yaw }
}

export function frameOriginInMap(frame, mapFrame, tfMessage) {
  if (typeof frame !== 'string' || !frame.trim()) return null
  return poseInMap({ x: 0, y: 0, yaw: 0, frame }, mapFrame, tfMessage)
}

export function goalFromMessage(message) {
  const pose = poseTo2D(message?.pose)
  return pose
    ? { ...pose, frame: message.header?.frame_id || 'map', stamp: stampToSeconds(message.header?.stamp) }
    : null
}

const DETECTION_MARKER_NAMESPACE = 'pengro_detections'
const MARKER_ACTION_ADD = 0
const MARKER_ACTION_DELETE = 2
const MARKER_ACTION_DELETEALL = 3
const MARKER_TYPE_LINE_STRIP = 4

export function normalizeDetectionArray(message) {
  if (!Array.isArray(message?.detections)) return null

  const arrayFrame = typeof message.header?.frame_id === 'string'
    ? message.header.frame_id.trim()
    : ''
  const arrayStamp = stampToSeconds(message.header?.stamp)
  const detections = []
  let invalidCount = 0

  message.detections.forEach((detection, sourceIndex) => {
    const detectionFrame = typeof detection?.header?.frame_id === 'string'
      ? detection.header.frame_id.trim()
      : ''
    const frameId = detectionFrame || arrayFrame
    const objectId = typeof detection?.object_id === 'string'
      ? detection.object_id.trim()
      : ''
    const classification = typeof detection?.classification === 'string'
      ? detection.classification.trim()
      : ''
    const boundary = detection?.boundary
    const validGeometry = detection?.rectangle_valid === true
      && Array.isArray(boundary)
      && boundary.length >= 2
      && boundary.every((point) => Number.isFinite(point?.x)
        && Number.isFinite(point?.y))

    if (!frameId || !objectId || !validGeometry) {
      invalidCount += 1
      return
    }

    const boundaryPoints = boundary.map(({ x, y }) => ({ x, y }))
    const boundaryCenter = boundaryPoints.reduce(
      (center, point) => ({ x: center.x + point.x, y: center.y + point.y }),
      { x: 0, y: 0 },
    )
    boundaryCenter.x /= boundaryPoints.length
    boundaryCenter.y /= boundaryPoints.length
    const positionX = Number.isFinite(detection.position_x)
      ? detection.position_x
      : boundaryCenter.x
    const positionY = Number.isFinite(detection.position_y)
      ? detection.position_y
      : boundaryCenter.y

    detections.push({
      id: objectId,
      classification: classification || 'Unclassified',
      x: positionX,
      y: positionY,
      length: Number.isFinite(detection.length) && detection.length > 0
        ? detection.length
        : null,
      width: Number.isFinite(detection.width) && detection.width > 0
        ? detection.width
        : null,
      perimeter: Number.isFinite(detection.perimeter) && detection.perimeter > 0
        ? detection.perimeter
        : null,
      orientation: Number.isFinite(detection.orientation)
        ? detection.orientation
        : null,
      positionEstimated: !Number.isFinite(detection.position_x)
        || !Number.isFinite(detection.position_y),
      rectangleValid: true,
      boundary: boundaryPoints,
      frameId,
      stamp: stampToSeconds(detection.header?.stamp) ?? arrayStamp,
      sourceIndex,
    })
  })

  return {
    frameId: arrayFrame || detections[0]?.frameId || '',
    stamp: arrayStamp,
    detections,
    invalidCount,
  }
}

export function transformDetectionArray(detections, targetFrame, tfMessage) {
  const graph = buildTransformGraph(tfMessage)
  const waitingForFrames = new Set()
  const transformed = []
  for (const detection of detections) {
    const transform = lookupTransform(graph, detection.frameId, targetFrame)
    if (!transform) {
      waitingForFrames.add(detection.frameId)
      continue
    }
    const position = transformPoint(detection, transform)
    transformed.push({
      ...detection,
      ...position,
      orientation: Number.isFinite(detection.orientation)
        ? detection.orientation + transform.yaw
        : null,
      boundary: detection.boundary.map((point) => transformPoint(point, transform)),
      frameId: targetFrame,
    })
  }
  return {
    detections: transformed,
    waitingForTransform: waitingForFrames.size,
    waitingForFrames: [...waitingForFrames],
  }
}

export function applyDetectionMarkerArray(currentMarkers, message) {
  if (!Array.isArray(message?.markers)) return null
  const markers = new Map(currentMarkers)
  for (const marker of message.markers) {
    if (marker?.action === MARKER_ACTION_DELETEALL) {
      markers.clear()
      continue
    }
    if (!Number.isInteger(marker?.id) || typeof marker.ns !== 'string') continue
    const key = `${marker.ns}:${marker.id}`
    if (marker.action === MARKER_ACTION_DELETE) {
      markers.delete(key)
    } else if (marker.action === MARKER_ACTION_ADD) {
      const points = Array.isArray(marker.points)
        && marker.points.every((point) => Number.isFinite(point?.x)
          && Number.isFinite(point?.y))
        ? marker.points.map(({ x, y }) => ({ x, y }))
        : null
      markers.set(key, {
        type: marker.type,
        points,
        text: typeof marker.text === 'string' ? marker.text : '',
      })
    }
  }
  return markers
}

export function hasDetectionBoundaryMarker(detection, markers) {
  return markers.get(
    `${DETECTION_MARKER_NAMESPACE}:${detection.sourceIndex * 2}`,
  )?.type === MARKER_TYPE_LINE_STRIP
}

export function filterDetectionsByMarkers(detections, markers) {
  return detections.flatMap((detection) => {
    if (!hasDetectionBoundaryMarker(detection, markers)) return []
    const marker = markers.get(
      `${DETECTION_MARKER_NAMESPACE}:${detection.sourceIndex * 2}`,
    )
    if (!Array.isArray(marker.points)) return [detection]
    const first = marker.points[0]
    const last = marker.points.at(-1)
    const boundaryClosed = Boolean(
      marker.points.length >= 4
      && first.x === last.x
      && first.y === last.y,
    )
    return [{ ...detection, boundaryClosed }]
  })
}

export function annotateDetectionBoundaries(detections, markers) {
  return detections.map((detection) => {
    const marker = markers.get(
      `${DETECTION_MARKER_NAMESPACE}:${detection.sourceIndex * 2}`,
    )
    const labelMarker = markers.get(
      `${DETECTION_MARKER_NAMESPACE}:${detection.sourceIndex * 2 + 1}`,
    )
    const markerPoints = marker?.type === MARKER_TYPE_LINE_STRIP
      ? marker.points
      : null
    const detectionBoundary = detection.boundary
    const markerFirst = markerPoints?.[0]
    const markerLast = markerPoints?.at(-1)
    const detectionFirst = detectionBoundary[0]
    const detectionLast = detectionBoundary.at(-1)
    const markerBoundaryClosed = Boolean(
      markerPoints?.length >= 4
      && markerFirst.x === markerLast.x
      && markerFirst.y === markerLast.y,
    )
    const detectionBoundaryClosed = Boolean(
      detectionBoundary.length >= 4
      && detectionFirst.x === detectionLast.x
      && detectionFirst.y === detectionLast.y,
    )
    const boundaryClosed = markerBoundaryClosed || detectionBoundaryClosed
    const markerText = labelMarker?.text || ''
    const confidenceMatch = markerText.match(/\bconfidence=([-+]?\d*\.?\d+(?:e[-+]?\d+)?)/i)
    const confidence = confidenceMatch ? Number(confidenceMatch[1]) : null
    const geometryStatus = markerText.match(/\b(FULLY_VALIDATED|PARTIALLY_VALIDATED)\b/)?.[1]
    const dimensionsEstimated = /\bdimensions=ESTIMATED_FROM_VISIBLE_SIDES\b/.test(markerText)
    const positionEstimated = /\bposition=ESTIMATED\b/.test(markerText)
    const perimeterEstimated = /\bperimeter=ESTIMATED\b/.test(markerText)

    return {
      ...detection,
      boundaryClosed,
      ...(geometryStatus ? { geometryStatus } : {}),
      ...(Number.isFinite(confidence) ? { geometryConfidence: confidence } : {}),
      ...(markerText ? {
        dimensionsEstimated,
        positionEstimated: detection.positionEstimated || positionEstimated,
        perimeterEstimated,
      } : {}),
    }
  })
}

export function isDetectionMessageFresh(receivedAt, now, maxAgeMs = 1500) {
  return Number.isFinite(receivedAt)
    && Number.isFinite(now)
    && now >= receivedAt
    && now - receivedAt <= maxAgeMs
}
