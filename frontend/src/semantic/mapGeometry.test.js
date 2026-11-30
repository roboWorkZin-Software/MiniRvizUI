import assert from 'node:assert/strict'
import test from 'node:test'
import { analyzeOccupancyMap } from './mapGeometry.js'

function createMap(width, height, resolution = 0.1, origin = { x: 0, y: 0, yaw: 0 }) {
  return {
    info: {
      width,
      height,
      resolution,
      origin: {
        position: { x: origin.x, y: origin.y },
        orientation: {
          x: 0,
          y: 0,
          z: Math.sin(origin.yaw / 2),
          w: Math.cos(origin.yaw / 2),
        },
      },
    },
    data: new Int8Array(width * height),
    frame: 'map',
  }
}

function addRectangle(map, x, y, width, height) {
  for (let row = y; row < y + height; row += 1) {
    for (let column = x; column < x + width; column += 1) {
      map.data[row * map.info.width + column] = 100
    }
  }
}

test('extracts perimeter, area, dimensions, pose, and a possible rectangular table', () => {
  const map = createMap(40, 30, 0.1, { x: 1, y: 2, yaw: 0 })
  addRectangle(map, 10, 10, 10, 8)

  const geometry = analyzeOccupancyMap(map)
  const [candidate] = geometry.candidates
  const [region] = geometry.regions

  assert.equal(geometry.statistics.regionCount, 1)
  assert.equal(candidate.classification, 'Possible Table')
  assert.ok(Math.abs(candidate.width - 1) < 1e-10)
  assert.ok(Math.abs(candidate.length - 0.8) < 1e-10)
  assert.ok(Math.abs(candidate.area - 0.8) < 1e-10)
  assert.ok(Math.abs(candidate.perimeter - 3.6) < 1e-10)
  assert.ok(Math.abs(candidate.x - 2.5) < 1e-10)
  assert.ok(Math.abs(candidate.y - 3.4) < 1e-10)
  assert.ok(Math.abs(candidate.yaw) < 1e-10)
  assert.ok(candidate.boundaryCoverage >= 0 && candidate.boundaryCoverage <= 1)
  assert.ok(candidate.observedBoundaryCoverage >= 0 && candidate.observedBoundaryCoverage <= 1)
  assert.ok(candidate.confidence >= 0 && candidate.confidence <= 1)
  assert.equal(candidate.contourSegments.length, 36)
  assert.equal(region.geometryStatus, 'OCCUPANCY_ESTIMATED')
  assert.ok(geometry.environmentBoundary.length > 0)
})

test('accepts a square table candidate while rejecting narrow objects, wall segments, and chair-sized regions', () => {
  const map = createMap(140, 40, 0.05)
  addRectangle(map, 4, 4, 16, 16)
  addRectangle(map, 30, 4, 17, 2)
  addRectangle(map, 55, 8, 70, 1)
  addRectangle(map, 120, 15, 5, 5)

  const geometry = analyzeOccupancyMap(map)
  assert.equal(geometry.candidates.length, 1)
  assert.ok(Math.abs(geometry.candidates[0].width - 0.8) < 1e-10)
  assert.ok(Math.abs(geometry.candidates[0].length - 0.8) < 1e-10)
  assert.equal(geometry.regions.filter(({ classification }) => classification !== 'Possible Table').length, 3)
})

test('rejects partial table outlines with incomplete sides and poor rectangularity', () => {
  const map = createMap(40, 30, 0.05)
  for (let x = 8; x < 32; x += 1) map.data[8 * map.info.width + x] = 100
  for (let y = 8; y < 24; y += 1) map.data[y * map.info.width + 8] = 100

  const geometry = analyzeOccupancyMap(map)
  assert.equal(geometry.candidates.length, 0)
  assert.ok(geometry.regions[0].rejectionReasons.includes('low_rectangularity')
    || geometry.regions[0].rejectionReasons.includes('low_side_coverage'))
})

test('rejects a rectangular region whose edge faces unknown map cells', () => {
  const map = createMap(40, 30, 0.05)
  addRectangle(map, 8, 8, 24, 16)
  for (let y = 8; y < 24; y += 1) {
    map.data[y * map.info.width + 32] = -1
  }

  const geometry = analyzeOccupancyMap(map)
  assert.equal(geometry.candidates.length, 0)
  assert.ok(geometry.regions[0].observedBoundaryCoverage < 0.85)
  assert.ok(geometry.regions[0].rejectionReasons.includes('insufficient_observed_boundary'))
})

test('separates multiple observed objects and excludes isolated noisy occupied cells', () => {
  const map = createMap(60, 30, 0.1)
  addRectangle(map, 4, 8, 10, 8)
  addRectangle(map, 28, 8, 8, 8)
  map.data[2 * map.info.width + 2] = 100
  map.data[2 * map.info.width + 20] = 100
  map.data[26 * map.info.width + 55] = 100

  const geometry = analyzeOccupancyMap(map)
  assert.equal(geometry.candidates.length, 2)
  assert.equal(geometry.statistics.noiseRegionCount, 3)
})

test('transforms extracted map geometry through a rotated OccupancyGrid origin', () => {
  const map = createMap(20, 20, 0.1, { x: 2, y: -1, yaw: Math.PI / 2 })
  addRectangle(map, 4, 4, 10, 8)

  const [candidate] = analyzeOccupancyMap(map).candidates
  assert.ok(Math.abs(candidate.x - 1.2) < 1e-10)
  assert.ok(Math.abs(candidate.y + 0.1) < 1e-10)
  assert.ok(Math.abs(candidate.yaw - Math.PI / 2) < 1e-10)
})

test('preserves the orientation and metric proportions of a rotated occupied rectangle', () => {
  const map = createMap(80, 80, 0.025)
  const yaw = Math.PI / 6
  const cosine = Math.cos(yaw)
  const sine = Math.sin(yaw)
  for (let y = 0; y < map.info.height; y += 1) {
    for (let x = 0; x < map.info.width; x += 1) {
      const dx = (x + 0.5 - 40) * map.info.resolution
      const dy = (y + 0.5 - 40) * map.info.resolution
      const localX = dx * cosine + dy * sine
      const localY = -dx * sine + dy * cosine
      if (Math.abs(localX) <= 0.4 && Math.abs(localY) <= 0.3) {
        map.data[y * map.info.width + x] = 100
      }
    }
  }

  const [candidate] = analyzeOccupancyMap(map).candidates
  assert.ok(candidate)
  assert.ok(Math.abs(candidate.yaw - yaw) < 0.1)
  assert.ok(Math.abs(candidate.width - 0.8) < 0.08)
  assert.ok(Math.abs(candidate.length - 0.6) < 0.08)
})

test('reports invalid table criteria instead of silently emitting candidates', () => {
  const result = analyzeOccupancyMap(createMap(10, 10), { minRectangularity: 1.2 })
  assert.match(result.error, /criteria are invalid/)
  assert.deepEqual(result.candidates, [])
})

test('bounds the explored environment from known cells instead of the full map rectangle', () => {
  const map = createMap(3, 3, 0.1)
  map.data.fill(-1)
  map.data[4] = 0

  const geometry = analyzeOccupancyMap(map)
  assert.equal(geometry.environmentBoundary.length, 4)
  assert.ok(geometry.environmentBoundary.every(([start, end]) => (
    [start.x, start.y, end.x, end.y].every((coordinate) => coordinate >= 0.1 && coordinate <= 0.2)
  )))
})
