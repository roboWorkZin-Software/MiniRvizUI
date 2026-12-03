export function quaternionToYaw(orientation = {}) {
  const { x = 0, y = 0, z = 0, w = 1 } = orientation
  return Math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
}

export function yawToQuaternion(yaw = 0) {
  return {
    x: 0,
    y: 0,
    z: Math.sin(yaw / 2),
    w: Math.cos(yaw / 2),
  }
}

export function initialPoseMessage(pose, frameId = 'map') {
  if (!Number.isFinite(pose?.x) || !Number.isFinite(pose?.y)
    || !Number.isFinite(pose?.yaw)) return null
  return {
    header: {
      frame_id: frameId || 'map',
      stamp: { sec: 0, nanosec: 0 },
    },
    pose: {
      pose: {
        position: { x: pose.x, y: pose.y, z: 0 },
        orientation: yawToQuaternion(pose.yaw),
      },
      covariance: [
        0.25, 0, 0, 0, 0, 0,
        0, 0.25, 0, 0, 0, 0,
        0, 0, 0, 0, 0, 0,
        0, 0, 0, 0, 0, 0,
        0, 0, 0, 0, 0, 0,
        0, 0, 0, 0, 0, 0.06853891945200942,
      ],
    },
  }
}

export function poseTo2D(pose) {
  const position = pose?.position
  if (!position || !Number.isFinite(position.x) || !Number.isFinite(position.y)) return null
  return {
    x: position.x,
    y: position.y,
    yaw: quaternionToYaw(pose.orientation),
  }
}

function validRosTime(value) {
  return Number.isInteger(value?.sec)
    && value.sec >= 0
    && Number.isInteger(value?.nanosec)
    && value.nanosec >= 0
    && value.nanosec < 1_000_000_000
}

export function normalizeMap(
  message,
  expectedFrameId = null,
  requireNonzeroStamp = false,
) {
  const info = message?.info
  const { width, height, resolution } = info || {}
  const data = message?.data
  const origin = info?.origin
  const position = origin?.position
  const orientation = origin?.orientation
  const frame = message?.header?.frame_id
  const stamp = message?.header?.stamp
  if (!Number.isInteger(width) || width <= 0 || !Number.isInteger(height) || height <= 0
    || !Number.isFinite(resolution) || resolution <= 0
    || !Array.isArray(data) && !ArrayBuffer.isView(data)
    || data.length !== width * height
    || typeof frame !== 'string' || !frame.trim()
    || expectedFrameId && frame !== expectedFrameId
    || !validRosTime(stamp)
    || requireNonzeroStamp && stamp.sec * 1_000_000_000 + stamp.nanosec <= 0
    || !validRosTime(info?.map_load_time)
    || !Number.isFinite(position?.x) || !Number.isFinite(position?.y)
    || !Number.isFinite(position?.z)
    || !Number.isFinite(orientation?.x) || !Number.isFinite(orientation?.y)
    || !Number.isFinite(orientation?.z) || !Number.isFinite(orientation?.w)
    || Math.hypot(
      orientation.x,
      orientation.y,
      orientation.z,
      orientation.w,
    ) === 0) {
    return null
  }
  for (const value of data) {
    if (typeof value !== 'number'
      || !Number.isInteger(value)
      || value < -1
      || value > 100) return null
  }
  return {
    info,
    data,
    frame,
    stamp,
  }
}

export function transformPoint(point, transform) {
  const cosine = Math.cos(transform.yaw)
  const sine = Math.sin(transform.yaw)
  return {
    x: transform.x + cosine * point.x - sine * point.y,
    y: transform.y + sine * point.x + cosine * point.y,
  }
}

export function worldPoseToScreenMatrix(pose, view) {
  const { x, y, yaw } = pose || {}
  const {
    width,
    height,
    scale,
    centerX,
    centerY,
    panX = 0,
    panY = 0,
  } = view || {}
  if (![x, y, yaw, width, height, scale, centerX, centerY, panX, panY]
    .every(Number.isFinite)
    || scale <= 0) return null

  const cosine = Math.cos(yaw)
  const sine = Math.sin(yaw)
  return [
    scale * cosine,
    -scale * sine,
    -scale * sine,
    -scale * cosine,
    width / 2 + panX + scale * (x - centerX),
    height / 2 + panY - scale * (y - centerY),
  ]
}

export function inverseTransform(transform) {
  const inverseYaw = -transform.yaw
  const translated = transformPoint({ x: -transform.x, y: -transform.y }, { x: 0, y: 0, yaw: inverseYaw })
  return { ...translated, yaw: inverseYaw }
}

export function composeTransforms(first, second) {
  const translated = transformPoint({ x: second.x, y: second.y }, first)
  return { ...translated, yaw: first.yaw + second.yaw }
}

export function stampToSeconds(stamp) {
  if (!stamp) return null
  const seconds = Number(stamp.sec ?? stamp.secs ?? 0)
  const nanoseconds = Number(stamp.nanosec ?? stamp.nsecs ?? 0)
  const value = seconds + nanoseconds / 1e9
  return Number.isFinite(value) && value > 0 ? value : null
}

export function interpolateTransformMessage(before, after, ratio) {
  const first = before.transform
  const second = after.transform
  const yaw1 = quaternionToYaw(first.rotation)
  const yaw2 = quaternionToYaw(second.rotation)
  const yawDelta = Math.atan2(Math.sin(yaw2 - yaw1), Math.cos(yaw2 - yaw1))
  const interpolate = (a, b) => a + (b - a) * ratio
  const yaw = yaw1 + yawDelta * ratio
  return {
    ...before,
    transform: {
      translation: {
        x: interpolate(first.translation?.x || 0, second.translation?.x || 0),
        y: interpolate(first.translation?.y || 0, second.translation?.y || 0),
        z: interpolate(first.translation?.z || 0, second.translation?.z || 0),
      },
      rotation: { x: 0, y: 0, z: Math.sin(yaw / 2), w: Math.cos(yaw / 2) },
    },
  }
}

export function buildTransformGraph(tfMessage) {
  const graph = new Map()
  if (!Array.isArray(tfMessage?.transforms)) return graph
  for (const transformMessage of tfMessage.transforms) {
    const transform = transformMessage?.transform
    const parent = typeof transformMessage?.header?.frame_id === 'string'
      ? transformMessage.header.frame_id.replace(/^\/+/, '')
      : ''
    const child = typeof transformMessage?.child_frame_id === 'string'
      ? transformMessage.child_frame_id.replace(/^\/+/, '')
      : ''
    if (!parent || !child || !transform) continue
    const translationX = transform.translation?.x
    const translationY = transform.translation?.y
    const rotation = transform.rotation
    const quaternionNorm = Math.hypot(
      rotation?.x,
      rotation?.y,
      rotation?.z,
      rotation?.w,
    )
    if (!Number.isFinite(translationX) || !Number.isFinite(translationY)
      || !Number.isFinite(quaternionNorm) || quaternionNorm <= 1e-12) continue
    const edge = {
      x: translationX,
      y: translationY,
      yaw: quaternionToYaw(rotation),
    }
    if (!graph.has(parent)) graph.set(parent, [])
    if (!graph.has(child)) graph.set(child, [])
    graph.get(parent).push({ frame: child, transform: inverseTransform(edge) })
    graph.get(child).push({ frame: parent, transform: edge })
  }
  return graph
}

export function lookupTransform(graph, fromFrame, toFrame) {
  const from = fromFrame?.replace(/^\/+/, '')
  const to = toFrame?.replace(/^\/+/, '')
  if (!from || !to) return null
  if (from === to) return { x: 0, y: 0, yaw: 0 }
  const queue = [{ frame: from, transform: { x: 0, y: 0, yaw: 0 } }]
  const visited = new Set([from])
  while (queue.length) {
    const current = queue.shift()
    for (const edge of graph.get(current.frame) || []) {
      if (visited.has(edge.frame)) continue
      const combined = composeTransforms(edge.transform, current.transform)
      if (edge.frame === to) return combined
      visited.add(edge.frame)
      queue.push({ frame: edge.frame, transform: combined })
    }
  }
  return null
}
