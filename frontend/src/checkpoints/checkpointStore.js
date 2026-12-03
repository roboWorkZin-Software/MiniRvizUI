const STORAGE_PREFIX = 'pengro-checkpoints:'

export const CHECKPOINT_CATEGORIES = [
  'Table',
  'Kitchen',
  'Charging Station',
  'Docking Station',
  'Entrance',
  'Pickup Point',
  'Delivery Point',
  'Custom',
]

const CATEGORY_PREFIXES = {
  Table: 'TABLE',
  Kitchen: 'KITCHEN',
  'Charging Station': 'CHARGE',
  'Docking Station': 'DOCK',
  Entrance: 'ENTRANCE',
  'Pickup Point': 'PICKUP',
  'Delivery Point': 'DELIVERY',
  Custom: 'CUSTOM',
}

export function checkpointStorageKey(mapId) {
  return `${STORAGE_PREFIX}${encodeURIComponent(mapId || '')}`
}

export function loadCheckpoints(mapId) {
  if (!mapId || typeof localStorage === 'undefined') return []
  try {
    const value = JSON.parse(localStorage.getItem(checkpointStorageKey(mapId)) || '[]')
    if (!Array.isArray(value)) throw new Error('Stored checkpoint data is not a list.')
    return value.filter((checkpoint) => isCheckpoint(checkpoint) && checkpoint.mapId === mapId)
  } catch (error) {
    throw new Error(`Could not load checkpoints for "${mapId}": ${error.message}`, { cause: error })
  }
}

export function loadAllCheckpoints() {
  if (typeof localStorage === 'undefined') {
    throw new Error('Checkpoint storage is unavailable in this environment.')
  }
  try {
    const mapIds = []
    for (let index = 0; index < localStorage.length; index += 1) {
      const key = localStorage.key(index)
      if (!key?.startsWith(STORAGE_PREFIX)) continue
      mapIds.push(decodeURIComponent(key.slice(STORAGE_PREFIX.length)))
    }
    return mapIds.flatMap((mapId) => loadCheckpoints(mapId))
  } catch (error) {
    throw new Error(`Could not load saved checkpoints: ${error.message}`, { cause: error })
  }
}

export function saveCheckpoints(mapId, checkpoints) {
  if (!mapId || typeof localStorage === 'undefined') {
    throw new Error('Checkpoint storage is unavailable for this map.')
  }
  if (!Array.isArray(checkpoints)
    || checkpoints.some((checkpoint) => !isCheckpoint(checkpoint) || checkpoint.mapId !== mapId)) {
    throw new Error('Checkpoint data is invalid.')
  }
  if (checkpoints.some((checkpoint, index) => hasDuplicateCheckpointId(
    checkpoints.slice(0, index),
    checkpoint.id,
  ))) {
    throw new Error('Checkpoint IDs must be unique within a map.')
  }
  try {
    localStorage.setItem(checkpointStorageKey(mapId), JSON.stringify(checkpoints))
  } catch (error) {
    throw new Error(`Could not save checkpoints for "${mapId}": ${error.message}`, { cause: error })
  }
}

export function migrateCheckpoints(oldMapId, newMapId) {
  if (!oldMapId || !newMapId || oldMapId === newMapId) return
  const checkpoints = loadCheckpoints(oldMapId)
  if (checkpoints.length) {
    saveCheckpoints(newMapId, checkpoints.map((checkpoint) => ({
      ...checkpoint,
      mapId: newMapId,
    })))
  }
  if (typeof localStorage !== 'undefined') {
    localStorage.removeItem(checkpointStorageKey(oldMapId))
  }
}

export function isCheckpoint(value) {
  return value
    && typeof value.mapId === 'string'
    && value.mapId.length > 0
    && typeof value.id === 'string'
    && typeof value.name === 'string'
    && CHECKPOINT_CATEGORIES.includes(value.category)
    && Number.isFinite(value.x)
    && Number.isFinite(value.y)
    && Number.isFinite(value.yaw)
    && typeof value.createdAt === 'string'
}

export function hasDuplicateCheckpointId(checkpoints, id, excludeId = '') {
  const normalized = id.trim().toUpperCase()
  return checkpoints.some((checkpoint) => (
    checkpoint.id.trim().toUpperCase() !== excludeId.trim().toUpperCase()
      && checkpoint.id.trim().toUpperCase() === normalized
  ))
}

export function suggestCheckpointId(checkpoints, category) {
  const prefix = CATEGORY_PREFIXES[category] || CATEGORY_PREFIXES.Custom
  const usedIds = new Set(checkpoints.map((checkpoint) => checkpoint.id.trim().toUpperCase()))
  let suffix = 1
  let id = `${prefix}_${String(suffix).padStart(2, '0')}`
  while (usedIds.has(id)) {
    suffix += 1
    id = `${prefix}_${String(suffix).padStart(2, '0')}`
  }
  return id
}
