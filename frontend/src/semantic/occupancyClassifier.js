export const OCCUPANCY_STATES = Object.freeze(['EMPTY', 'OCCUPIED', 'UNKNOWN'])

export function createOccupancyEvidence({
  minimumConfidence = 0.8,
  requiredObservations = 3,
  maximumObservationGapMs = 2000,
} = {}) {
  const observations = new Map()
  return {
    observe(tableId, { state, confidence, timestampMs }) {
      if (!OCCUPANCY_STATES.includes(state) || state === 'UNKNOWN'
        || !Number.isFinite(confidence) || confidence < minimumConfidence
        || !Number.isFinite(timestampMs)) {
        observations.delete(tableId)
        return 'UNKNOWN'
      }
      const previous = observations.get(tableId)
      const recent = previous && previous.state === state
        && timestampMs > previous.timestampMs
        && timestampMs - previous.timestampMs <= maximumObservationGapMs
        ? previous.count + 1
        : 1
      observations.set(tableId, { state, timestampMs, count: recent })
      return recent >= requiredObservations ? state : 'UNKNOWN'
    },
    clear(tableId) {
      observations.delete(tableId)
    },
    clearAll() {
      observations.clear()
    },
  }
}
