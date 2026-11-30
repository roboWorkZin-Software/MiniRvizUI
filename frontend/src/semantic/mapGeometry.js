import { quaternionToYaw } from '../utils/coordinateUtils.js'

export const DEFAULT_TABLE_SIZE_RANGE = Object.freeze({
  min: 0.35,
  max: 3,
  minPerimeter: 1.8,
  maxPerimeter: 8,
  minRectangularity: 0.68,
  minBoundaryCoverage: 0.7,
  minObservedBoundaryCoverage: 0.85,
  minPerimeterAgreement: 0.6,
  minOccupiedCells: 8,
})

function emptyAnalysis(error = '') {
  return {
    environmentBoundary: [],
    regions: [],
    candidates: [],
    statistics: { regionCount: 0, candidateCount: 0, rejectedCount: 0, noiseRegionCount: 0 },
    error,
  }
}

function validMap(map) {
  const { width, height, resolution } = map?.info || {}
  const position = map?.info?.origin?.position
  const orientation = map?.info?.origin?.orientation
  return Number.isInteger(width) && width > 0
    && Number.isInteger(height) && height > 0
    && Number.isFinite(resolution) && resolution > 0
    && Number.isFinite(position?.x) && Number.isFinite(position?.y)
    && Number.isFinite(orientation?.x) && Number.isFinite(orientation?.y)
    && Number.isFinite(orientation?.z) && Number.isFinite(orientation?.w)
    && (Array.isArray(map.data) || ArrayBuffer.isView(map.data))
    && map.data.length === width * height
}

function validCriteria(criteria) {
  const values = [
    criteria.min, criteria.max, criteria.minPerimeter, criteria.maxPerimeter,
    criteria.minRectangularity, criteria.minBoundaryCoverage,
    criteria.minObservedBoundaryCoverage, criteria.minPerimeterAgreement,
    criteria.minOccupiedCells,
  ]
  return values.every(Number.isFinite)
    && criteria.min > 0 && criteria.max >= criteria.min
    && criteria.minPerimeter > 0 && criteria.maxPerimeter >= criteria.minPerimeter
    && criteria.minRectangularity >= 0 && criteria.minRectangularity <= 1
    && criteria.minBoundaryCoverage >= 0 && criteria.minBoundaryCoverage <= 1
    && criteria.minObservedBoundaryCoverage >= 0 && criteria.minObservedBoundaryCoverage <= 1
    && criteria.minPerimeterAgreement >= 0 && criteria.minPerimeterAgreement <= 1
    && Number.isInteger(criteria.minOccupiedCells) && criteria.minOccupiedCells > 0
}

function overlapsTable(candidate, table) {
  const dx = candidate.x - table.x
  const dy = candidate.y - table.y
  const yaw = table.yaw || 0
  const localX = dx * Math.cos(yaw) + dy * Math.sin(yaw)
  const localY = -dx * Math.sin(yaw) + dy * Math.cos(yaw)
  return Math.abs(localX) <= table.width / 2 + 0.15
    && Math.abs(localY) <= table.length / 2 + 0.15
}

function worldPoint(gridX, gridY, resolution, origin, originYaw) {
  const localX = gridX * resolution
  const localY = gridY * resolution
  return {
    x: origin.x + localX * Math.cos(originYaw) - localY * Math.sin(originYaw),
    y: origin.y + localX * Math.sin(originYaw) + localY * Math.cos(originYaw),
  }
}

function addBoundarySegment(segments, startX, startY, endX, endY, resolution, origin, originYaw) {
  segments.push([
    worldPoint(startX, startY, resolution, origin, originYaw),
    worldPoint(endX, endY, resolution, origin, originYaw),
  ])
}

function edgeCoverage(queue, tail, width, meanX, meanY, cosine, sine, minU, maxU, minV, maxV) {
  const binCount = (minimum, maximum) => Math.max(1, Math.ceil(maximum - minimum + 1))
  const uBins = binCount(minU, maxU)
  const vBins = binCount(minV, maxV)
  const edges = [new Set(), new Set(), new Set(), new Set()]
  const tolerance = 1.25
  const bin = (value, minimum, count) => Math.min(
    count - 1,
    Math.max(0, Math.floor(value - minimum)),
  )

  for (let index = 0; index < tail; index += 1) {
    const cell = queue[index]
    const dx = cell % width + 0.5 - meanX
    const dy = Math.floor(cell / width) + 0.5 - meanY
    const u = dx * cosine + dy * sine
    const v = -dx * sine + dy * cosine
    if (u - minU <= tolerance) edges[0].add(bin(v, minV, vBins))
    if (maxU - u <= tolerance) edges[1].add(bin(v, minV, vBins))
    if (v - minV <= tolerance) edges[2].add(bin(u, minU, uBins))
    if (maxV - v <= tolerance) edges[3].add(bin(u, minU, uBins))
  }

  const covered = edges.reduce((sum, side) => sum + side.size, 0)
  return covered / (2 * uBins + 2 * vBins)
}

function observedBoundaryCoverage({
  queue,
  tail,
  width,
  height,
  data,
  labels,
  componentId,
  meanX,
  meanY,
  cosine,
  sine,
  minU,
  maxU,
  minV,
  maxV,
}) {
  const uBins = Math.max(1, Math.ceil(maxU - minU + 1))
  const vBins = Math.max(1, Math.ceil(maxV - minV + 1))
  const edges = [new Set(), new Set(), new Set(), new Set()]
  const sideNormals = [
    [-cosine, -sine],
    [cosine, sine],
    [sine, -cosine],
    [-sine, cosine],
  ]
  const neighbors = [
    [-1, 0],
    [-1, -1],
    [-1, 1],
    [1, 0],
    [1, -1],
    [1, 1],
    [0, -1],
    [0, 1],
  ]
  const bin = (value, minimum, count) => Math.min(
    count - 1,
    Math.max(0, Math.floor(value - minimum)),
  )

  for (let index = 0; index < tail; index += 1) {
    const cell = queue[index]
    const x = cell % width
    const y = Math.floor(cell / width)
    const dx = x + 0.5 - meanX
    const dy = y + 0.5 - meanY
    const u = dx * cosine + dy * sine
    const v = -dx * sine + dy * cosine
    const observedDirections = neighbors.filter(([offsetX, offsetY]) => {
      const neighborX = x + offsetX
      const neighborY = y + offsetY
      if (neighborX < 0 || neighborY < 0 || neighborX >= width || neighborY >= height) return false
      const neighbor = neighborY * width + neighborX
      return Number(data[neighbor]) >= 0
        && Number(data[neighbor]) < 50
        && labels[neighbor] !== componentId
    })

    for (let side = 0; side < sideNormals.length; side += 1) {
      const [normalX, normalY] = sideNormals[side]
      const hasObservedFreeNeighbor = observedDirections.some(([offsetX, offsetY]) => (
        offsetX * normalX + offsetY * normalY >= 0.65
      ))
      if (!hasObservedFreeNeighbor) continue
      if (side === 0 && u - minU <= 1.25) edges[side].add(bin(v, minV, vBins))
      if (side === 1 && maxU - u <= 1.25) edges[side].add(bin(v, minV, vBins))
      if (side === 2 && v - minV <= 1.25) edges[side].add(bin(u, minU, uBins))
      if (side === 3 && maxV - v <= 1.25) edges[side].add(bin(u, minU, uBins))
    }
  }

  const covered = edges.reduce((sum, side) => sum + side.size, 0)
  return covered / (2 * uBins + 2 * vBins)
}

function regionGeometry({
  componentId,
  seed,
  queue,
  tail,
  labels,
  map,
  criteria,
  origin,
  originYaw,
}) {
  const { width: mapWidth, height: mapHeight, resolution } = map.info
  let meanX = 0
  let meanY = 0
  for (let index = 0; index < tail; index += 1) {
    const cell = queue[index]
    meanX += cell % mapWidth + 0.5
    meanY += Math.floor(cell / mapWidth) + 0.5
  }
  meanX /= tail
  meanY /= tail

  let varianceX = 0
  let varianceY = 0
  let covariance = 0
  for (let index = 0; index < tail; index += 1) {
    const cell = queue[index]
    const dx = cell % mapWidth + 0.5 - meanX
    const dy = Math.floor(cell / mapWidth) + 0.5 - meanY
    varianceX += dx * dx
    varianceY += dy * dy
    covariance += dx * dy
  }

  const principalYaw = 0.5 * Math.atan2(2 * covariance, varianceX - varianceY)
  const cosine = Math.cos(principalYaw)
  const sine = Math.sin(principalYaw)
  let minU = Infinity
  let maxU = -Infinity
  let minV = Infinity
  let maxV = -Infinity
  for (let index = 0; index < tail; index += 1) {
    const cell = queue[index]
    const dx = cell % mapWidth + 0.5 - meanX
    const dy = Math.floor(cell / mapWidth) + 0.5 - meanY
    const u = dx * cosine + dy * sine
    const v = -dx * sine + dy * cosine
    minU = Math.min(minU, u)
    maxU = Math.max(maxU, u)
    minV = Math.min(minV, v)
    maxV = Math.max(maxV, v)
  }

  const cellExtent = Math.abs(cosine) + Math.abs(sine)
  const spanU = (maxU - minU + cellExtent) * resolution
  const spanV = (maxV - minV + cellExtent) * resolution
  const objectWidth = spanU
  const length = spanV
  const orientation = originYaw + principalYaw
  const centerU = (minU + maxU) / 2
  const centerV = (minV + maxV) / 2
  const centerGridX = meanX + centerU * cosine - centerV * sine
  const centerGridY = meanY + centerU * sine + centerV * cosine
  const position = worldPoint(centerGridX, centerGridY, resolution, origin, originYaw)
  const area = tail * resolution * resolution
  const footprintArea = length * objectWidth
  const rectangularity = Math.min(1, area / footprintArea)
  const boundaryCoverage = edgeCoverage(
    queue, tail, mapWidth, meanX, meanY,
    cosine, sine, minU, maxU, minV, maxV,
  )
  const observedCoverage = observedBoundaryCoverage({
    queue,
    tail,
    width: mapWidth,
    height: mapHeight,
    data: map.data,
    labels,
    componentId,
    meanX,
    meanY,
    cosine,
    sine,
    minU,
    maxU,
    minV,
    maxV,
  })

  const contourSegments = []
  let boundaryEdgeCount = 0
  const hasComponentCell = (x, y) => x >= 0 && y >= 0 && x < mapWidth && y < mapHeight
    && labels[y * mapWidth + x] === componentId
  for (let index = 0; index < tail; index += 1) {
    const cell = queue[index]
    const x = cell % mapWidth
    const y = Math.floor(cell / mapWidth)
    if (!hasComponentCell(x, y - 1)) {
      addBoundarySegment(contourSegments, x, y, x + 1, y, resolution, origin, originYaw)
      boundaryEdgeCount += 1
    }
    if (!hasComponentCell(x + 1, y)) {
      addBoundarySegment(contourSegments, x + 1, y, x + 1, y + 1, resolution, origin, originYaw)
      boundaryEdgeCount += 1
    }
    if (!hasComponentCell(x, y + 1)) {
      addBoundarySegment(contourSegments, x + 1, y + 1, x, y + 1, resolution, origin, originYaw)
      boundaryEdgeCount += 1
    }
    if (!hasComponentCell(x - 1, y)) {
      addBoundarySegment(contourSegments, x, y + 1, x, y, resolution, origin, originYaw)
      boundaryEdgeCount += 1
    }
  }

  const perimeter = boundaryEdgeCount * resolution
  const expectedPerimeter = 2 * (length + objectWidth)
  const perimeterAgreement = Math.max(
    0,
    1 - Math.abs(perimeter - expectedPerimeter) / expectedPerimeter,
  )
  const reasons = []
  if (tail < criteria.minOccupiedCells) reasons.push('too_few_occupied_cells')
  if (objectWidth < criteria.min || length < criteria.min
    || objectWidth > criteria.max || length > criteria.max) {
    reasons.push('dimensions_out_of_range')
  }
  if (perimeter < criteria.minPerimeter || perimeter > criteria.maxPerimeter) {
    reasons.push('perimeter_out_of_range')
  }
  if (rectangularity < criteria.minRectangularity) reasons.push('low_rectangularity')
  if (boundaryCoverage < criteria.minBoundaryCoverage) reasons.push('low_side_coverage')
  if (observedCoverage < criteria.minObservedBoundaryCoverage) {
    reasons.push('insufficient_observed_boundary')
  }
  if (perimeterAgreement < criteria.minPerimeterAgreement) reasons.push('perimeter_shape_mismatch')

  const candidate = reasons.length === 0
  const confidence = (
    rectangularity + boundaryCoverage + perimeterAgreement
  ) / 3
  const shapeLooksRectangular = rectangularity >= criteria.minRectangularity
    && boundaryCoverage >= criteria.minBoundaryCoverage * 0.7

  return {
    id: `region-${seed}`,
    candidateId: candidate ? `candidate-${seed}` : null,
    x: position.x,
    y: position.y,
    width: objectWidth,
    length,
    yaw: Math.atan2(Math.sin(orientation), Math.cos(orientation)),
    area,
    footprintArea,
    perimeter,
    rectangularity,
    boundaryCoverage,
    observedBoundaryCoverage: observedCoverage,
    perimeterAgreement,
    confidence,
    occupiedCellCount: tail,
    contourSegments,
    classification: candidate
      ? 'Possible Table'
      : shapeLooksRectangular ? 'Rectangular Object' : 'Other Object',
    geometryStatus: 'OCCUPANCY_ESTIMATED',
    estimated: true,
    rejectionReasons: candidate ? [] : reasons,
  }
}

export function analyzeOccupancyMap(map, options = {}) {
  if (!validMap(map)) return emptyAnalysis('Waiting for a valid OccupancyGrid.')
  const criteria = { ...DEFAULT_TABLE_SIZE_RANGE, ...options }
  if (!validCriteria(criteria)) return emptyAnalysis('Table geometry criteria are invalid.')

  const { width, height, resolution } = map.info
  const data = map.data
  const originPosition = map.info.origin?.position || { x: 0, y: 0 }
  const origin = { x: originPosition.x || 0, y: originPosition.y || 0 }
  const originYaw = quaternionToYaw(map.info.origin?.orientation)
  const environmentBoundary = []

  const isKnown = (x, y) => x >= 0 && y >= 0 && x < width && y < height
    && Number(data[y * width + x]) >= 0
  for (let y = 0; y < height; y += 1) {
    for (let x = 0; x < width; x += 1) {
      if (!isKnown(x, y)) continue
      if (!isKnown(x, y - 1)) {
        addBoundarySegment(environmentBoundary, x, y, x + 1, y, resolution, origin, originYaw)
      }
      if (!isKnown(x + 1, y)) {
        addBoundarySegment(environmentBoundary, x + 1, y, x + 1, y + 1, resolution, origin, originYaw)
      }
      if (!isKnown(x, y + 1)) {
        addBoundarySegment(environmentBoundary, x + 1, y + 1, x, y + 1, resolution, origin, originYaw)
      }
      if (!isKnown(x - 1, y)) {
        addBoundarySegment(environmentBoundary, x, y + 1, x, y, resolution, origin, originYaw)
      }
    }
  }

  const labels = new Int32Array(data.length)
  const queue = new Int32Array(data.length)
  const regions = []
  const detectedCandidates = []
  let componentId = 0
  let noiseRegionCount = 0

  for (let seed = 0; seed < data.length; seed += 1) {
    if (labels[seed] || Number(data[seed]) < 50) continue
    componentId += 1
    let head = 0
    let tail = 0
    queue[tail] = seed
    tail += 1
    labels[seed] = componentId

    while (head < tail) {
      const cell = queue[head]
      head += 1
      const x = cell % width
      const y = Math.floor(cell / width)
      for (let offsetY = -1; offsetY <= 1; offsetY += 1) {
        for (let offsetX = -1; offsetX <= 1; offsetX += 1) {
          if (offsetX === 0 && offsetY === 0) continue
          const neighborX = x + offsetX
          const neighborY = y + offsetY
          if (neighborX < 0 || neighborX >= width || neighborY < 0 || neighborY >= height) continue
          const neighbor = neighborY * width + neighborX
          if (!labels[neighbor] && Number(data[neighbor]) >= 50) {
            labels[neighbor] = componentId
            queue[tail] = neighbor
            tail += 1
          }
        }
      }
    }

    if (tail < 3) {
      noiseRegionCount += 1
      continue
    }

    const region = regionGeometry({
      componentId,
      seed,
      queue,
      tail,
      labels,
      map,
      criteria,
      origin,
      originYaw,
    })
    regions.push(region)
    if (region.classification === 'Possible Table') {
      detectedCandidates.push({
        ...region,
        id: region.candidateId,
        source: 'occupancy_map',
        detectionStatus: 'map_geometry',
        confirmationStatus: 'unconfirmed',
      })
    }
  }

  const existingTables = Array.isArray(options.existingTables) ? options.existingTables : []
  const candidates = detectedCandidates.filter(
    (candidate) => !existingTables.some((table) => overlapsTable(candidate, table)),
  )
  const rejectionReasons = {}
  for (const region of regions) {
    for (const reason of region.rejectionReasons) {
      rejectionReasons[reason] = (rejectionReasons[reason] || 0) + 1
    }
  }

  return {
    environmentBoundary,
    regions,
    candidates,
    statistics: {
      regionCount: regions.length,
      candidateCount: candidates.length,
      possibleTableCount: detectedCandidates.length,
      assignedCount: detectedCandidates.length - candidates.length,
      rejectedCount: regions.filter(({ rejectionReasons }) => rejectionReasons.length > 0).length,
      noiseRegionCount,
      rejectionReasons,
    },
    error: '',
  }
}
