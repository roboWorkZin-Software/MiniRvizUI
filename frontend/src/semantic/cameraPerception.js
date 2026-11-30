import { OCCUPANCY_STATES } from './occupancyClassifier.js'

function occupancyState(value) {
  if (typeof value === 'string') {
    const normalized = value.toUpperCase()
    return OCCUPANCY_STATES.includes(normalized) ? normalized : null
  }
  return ({ 0: 'UNKNOWN', 1: 'EMPTY', 2: 'OCCUPIED' })[value] || null
}

export function normalizeTableOccupancyMessage(message, receivedAt = Date.now()) {
  const rows = message?.tables || message?.table_occupancies || message?.occupancies
  if (!Array.isArray(rows)) return []
  return rows.flatMap((row) => {
    const rawTableId = row.table_id || row.tableId || row.id
    if (typeof rawTableId !== 'string' || !/^TABLE[_-]?\d+$/i.test(rawTableId.trim())) return []
    const tableId = rawTableId.trim().toUpperCase().replace('-', '_')
    const state = occupancyState(row.state ?? row.status)
    if (!state) return []
    return [{
      tableId,
      state,
      confidence: Number.isFinite(row.confidence) ? Math.max(0, Math.min(1, row.confidence)) : null,
      timestampMs: receivedAt,
    }]
  })
}

function poseFromTrack(track) {
  return track.pose?.pose?.pose
    || track.pose?.pose
    || track.pose
    || track.position
    || null
}

export function normalizeTrackedPeopleMessage(message) {
  const tracks = message?.tracks || message?.people
  if (!Array.isArray(tracks)) return []
  return tracks.flatMap((track) => {
    const pose = poseFromTrack(track)
    const position = pose?.position || pose
    const confidence = track.confidence ?? track.detection_confidence
    const id = track.track_id ?? track.id
    if (id === undefined || !Number.isFinite(position?.x) || !Number.isFinite(position?.y)
      || !Number.isFinite(confidence) || confidence < 0.6) return []
    return [{
      id: String(id),
      pose,
      confidence: Number.isFinite(confidence) ? Math.max(0, Math.min(1, confidence)) : null,
      tableId: typeof track.table_id === 'string' ? track.table_id.trim().toUpperCase() : '',
      posture: typeof track.posture === 'string' ? track.posture : '',
      interactionState: typeof track.interaction_state === 'string' ? track.interaction_state.toUpperCase() : '',
      frame: track.header?.frame_id || message.header?.frame_id || '',
      stamp: track.header?.stamp || message.header?.stamp || null,
    }]
  })
}

export function normalizePerceptionStatus(message) {
  if (!message) return null
  return {
    rgbConnected: typeof message.rgb_connected === 'boolean' ? message.rgb_connected : null,
    depthConnected: typeof message.depth_connected === 'boolean' ? message.depth_connected : null,
    detectorReady: typeof message.detector_ready === 'boolean' ? message.detector_ready : null,
    message: typeof message.message === 'string' ? message.message : '',
  }
}

