export const SEMANTIC_MAP_STORAGE_KEY = 'pengro-semantic-map-v1'

export function emptySemanticMap(frame = 'map') {
  return {
    version: 1,
    frame,
    areas: [],
    tables: [],
    chairs: [],
  }
}

export function parseSemanticMap(value) {
  if (!value || value.version !== 1 || !Array.isArray(value.areas)
    || !Array.isArray(value.tables) || !Array.isArray(value.chairs)) {
    throw new Error('The semantic map JSON has an unsupported or invalid structure.')
  }
  const ids = [
    ...value.tables.map((item) => item.id),
    ...value.areas.map((item) => item.id),
    ...value.chairs.map((item) => item.id),
    ...value.tables.flatMap((table) => (table.chairs || []).map((chair, index) => (
      chair?.id || `${table.id}_CHAIR_${String(index + 1).padStart(2, '0')}`
    ))),
  ]
  const normalizedIds = ids.map((id) => typeof id === 'string' ? id.trim().toUpperCase() : '')
  if (normalizedIds.some((id) => !id)
    || new Set(normalizedIds).size !== normalizedIds.length) {
    throw new Error('The semantic map contains missing or duplicate object IDs.')
  }
  const hasPoint = (item) => item && Number.isFinite(item.x) && Number.isFinite(item.y)
  const hasRegion = (item) => hasPoint(item) && Number.isFinite(item.width) && item.width > 0
    && Number.isFinite(item.length) && item.length > 0
  const hasMapGeometry = (geometry) => geometry === undefined || (
    geometry
    && geometry.source === 'occupancy_grid'
    && Number.isFinite(geometry.observedArea) && geometry.observedArea > 0
    && Number.isFinite(geometry.observedPerimeter) && geometry.observedPerimeter > 0
    && Number.isFinite(geometry.footprintArea) && geometry.footprintArea > 0
    && Number.isFinite(geometry.rectangularity)
    && geometry.rectangularity >= 0 && geometry.rectangularity <= 1
    && Number.isFinite(geometry.boundaryCoverage)
    && geometry.boundaryCoverage >= 0 && geometry.boundaryCoverage <= 1
    && Number.isFinite(geometry.observedBoundaryCoverage)
    && geometry.observedBoundaryCoverage >= 0 && geometry.observedBoundaryCoverage <= 1
    && Number.isFinite(geometry.confidence)
    && geometry.confidence >= 0 && geometry.confidence <= 1
    && Number.isInteger(geometry.occupiedCellCount) && geometry.occupiedCellCount > 0
  )
  if (value.tables.some((table) => !hasRegion(table) || !Array.isArray(table.chairs)
    || table.chairs.some((chair) => !hasPoint(chair))
    || (table.yaw !== undefined && !Number.isFinite(table.yaw))
    || !hasMapGeometry(table.mapGeometry)
    || (table.detectionStatus !== undefined && !['manual', 'map_geometry'].includes(table.detectionStatus))
    || (table.confirmationStatus !== undefined && !['confirmed', 'corrected'].includes(table.confirmationStatus)))
    || value.areas.some((area) => !hasPoint(area) || (area.kind !== 'marker' && !hasRegion(area))
      || (area.yaw !== undefined && !Number.isFinite(area.yaw)))
    || value.chairs.some((chair) => !hasPoint(chair) || (chair.yaw !== undefined && !Number.isFinite(chair.yaw)))) {
    throw new Error('The semantic map contains invalid map coordinates or dimensions.')
  }
  if (value.tables.some((table) => table.occupancy && !['EMPTY', 'OCCUPIED', 'UNKNOWN'].includes(table.occupancy))) {
    throw new Error('Table occupancy must be EMPTY, OCCUPIED, or UNKNOWN.')
  }
  const parsed = { ...value }
  delete parsed.checkpoints
  parsed.tables = value.tables.map((table) => ({
    ...table,
    id: table.id.trim().toUpperCase(),
    chairCount: Number.isInteger(table.chairCount) && table.chairCount >= 0
      ? table.chairCount
      : table.chairs.length,
    chairs: table.chairs.map((chair, index) => ({
      ...chair,
      id: typeof chair.id === 'string' && chair.id.trim()
        ? chair.id.trim().toUpperCase()
        : `${table.id.trim().toUpperCase()}_CHAIR_${String(index + 1).padStart(2, '0')}`,
    })),
    detectionStatus: table.detectionStatus || 'manual',
    confirmationStatus: table.confirmationStatus || 'confirmed',
    occupancy: 'UNKNOWN',
  }))
  parsed.areas = value.areas.map((area) => ({ ...area, id: area.id.trim().toUpperCase() }))
  parsed.chairs = value.chairs.map((chair) => ({
    ...chair,
    id: chair.id.trim().toUpperCase(),
    width: Number.isFinite(chair.width) && chair.width > 0 ? chair.width : 0.3,
    length: Number.isFinite(chair.length) && chair.length > 0 ? chair.length : 0.3,
  }))
  return parsed
}

export function createTable({
  id,
  x,
  y,
  width = 1.2,
  length = 0.8,
  yaw = 0,
  chairCount = 0,
  detectionStatus = 'manual',
  confirmationStatus = 'confirmed',
  sourceCandidateId,
  mapGeometry,
}) {
  const count = Math.max(0, Math.min(12, Math.round(chairCount)))
  const chairs = Array.from({ length: count }, (_, index) => {
    const sideCount = Math.ceil(count / 2)
    const side = index < sideCount ? -1 : 1
    const offsetIndex = index < sideCount ? index : index - sideCount
    const offsets = sideCount === 1 ? [0] : Array.from(
      { length: sideCount },
      (_, offset) => (offset - (sideCount - 1) / 2) * Math.min(0.42, width / sideCount),
    )
    const localX = offsets[offsetIndex]
    const localY = side * (length / 2 + 0.24)
    const cos = Math.cos(yaw)
    const sin = Math.sin(yaw)
    return {
      id: `${id}_CHAIR_${String(index + 1).padStart(2, '0')}`,
      x: x + localX * cos - localY * sin,
      y: y + localX * sin + localY * cos,
      yaw: yaw + (side < 0 ? -Math.PI / 2 : Math.PI / 2),
    }
  })
  return {
    id,
    x,
    y,
    width,
    length,
    yaw,
    chairCount: count,
    chairs,
    detectionStatus,
    confirmationStatus,
    ...(sourceCandidateId ? { sourceCandidateId } : {}),
    ...(mapGeometry ? { mapGeometry } : {}),
    occupancy: 'UNKNOWN',
  }
}

export function transformTable(table, updates) {
  const next = { ...table, ...updates }
  const scaleX = next.width / table.width
  const scaleY = next.length / table.length
  const rotation = (next.yaw || 0) - (table.yaw || 0)
  const cos = Math.cos(rotation)
  const sin = Math.sin(rotation)
  const chairs = (table.chairs || []).map((chair) => {
    const dx = chair.x - table.x
    const dy = chair.y - table.y
    const localX = (dx * Math.cos(table.yaw || 0) + dy * Math.sin(table.yaw || 0)) * scaleX
    const localY = (-dx * Math.sin(table.yaw || 0) + dy * Math.cos(table.yaw || 0)) * scaleY
    return {
      ...chair,
      x: next.x + localX * cos - localY * sin,
      y: next.y + localX * sin + localY * cos,
      yaw: (chair.yaw || 0) + rotation,
    }
  })
  return { ...next, chairs }
}

export function mapGridSignature(map, frame = 'map') {
  if (!map?.info) return null
  return `frame:${frame}`
}

export function loadSemanticMaps() {
  const stored = localStorage.getItem(SEMANTIC_MAP_STORAGE_KEY)
  if (!stored) return {}
  const parsed = JSON.parse(stored)
  if (parsed.version === 1 && parsed.maps && typeof parsed.maps === 'object') {
    return Object.fromEntries(Object.entries(parsed.maps).map(([signature, map]) => [
      signature,
      parseSemanticMap(map),
    ]))
  }
  const legacyMap = parseSemanticMap(parsed)
  return { [legacyMap.mapSignature || `frame:${legacyMap.frame || 'map'}`]: legacyMap }
}
