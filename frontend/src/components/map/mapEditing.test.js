import assert from 'node:assert/strict'
import test from 'node:test'
import {
  gridCellToWorld,
  gridLineCells,
  inspectOccupancyCell,
  paintGridRegion,
  paintGridStroke,
  worldToGridCell,
} from './mapEditing.js'

const map = {
  info: {
    width: 4,
    height: 3,
    resolution: 0.5,
    origin: {
      position: { x: 1, y: -2 },
      orientation: { x: 0, y: 0, z: Math.SQRT1_2, w: Math.SQRT1_2 },
    },
  },
  data: Array(12).fill(-1),
}

test('converts rotated map-frame points into OccupancyGrid cells', () => {
  assert.deepEqual(worldToGridCell(map, { x: 0.75, y: -1.75 }), { x: 0, y: 0 })
  assert.equal(worldToGridCell(map, { x: 3, y: 1 }), null)
})

test('classifies actual occupancy values and returns the occupied cell center in the map frame', () => {
  const occupancyMap = {
    ...map,
    data: [65, 0, -1, 50, 100, 25, 64, 26, 0, 0, 0, 0],
  }
  const firstCellCenter = gridCellToWorld(occupancyMap, { x: 0, y: 0 })
  assert.ok(Math.abs(firstCellCenter.x - 0.75) < 1e-10)
  assert.ok(Math.abs(firstCellCenter.y + 1.75) < 1e-10)
  assert.deepEqual(inspectOccupancyCell(occupancyMap, firstCellCenter), {
    kind: 'occupied',
    cell: { x: 0, y: 0 },
    value: 65,
    point: firstCellCenter,
  })
  assert.equal(inspectOccupancyCell(
    occupancyMap,
    gridCellToWorld(occupancyMap, { x: 1, y: 0 }),
  ).kind, 'free')
  assert.equal(inspectOccupancyCell(
    occupancyMap,
    gridCellToWorld(occupancyMap, { x: 2, y: 0 }),
  ).kind, 'unknown')
  occupancyMap.data[0] = 101
  assert.equal(inspectOccupancyCell(occupancyMap, firstCellCenter).kind, 'invalid')
  assert.equal(inspectOccupancyCell(occupancyMap, { x: 3, y: 1 }).kind, 'outside')
})

test('rasterizes a continuous grid line with Bresenham cells', () => {
  assert.deepEqual(gridLineCells({ x: 0, y: 0 }, { x: 3, y: 2 }), [
    { x: 0, y: 0 },
    { x: 1, y: 1 },
    { x: 2, y: 1 },
    { x: 3, y: 2 },
  ])
})

test('paints strokes and selected regions into copied OccupancyGrid data', () => {
  const painted = paintGridStroke(map, { x: 0, y: 0 }, { x: 2, y: 0 }, 100)
  assert.notEqual(painted, map)
  assert.deepEqual(painted.data.slice(0, 4), [100, 100, 100, -1])
  assert.ok(map.data.every((value) => value === -1))

  const filled = paintGridRegion(painted, {
    minX: 1,
    maxX: 2,
    minY: 1,
    maxY: 2,
  }, 0)
  assert.deepEqual(filled.data.slice(4), [-1, 0, 0, -1, -1, 0, 0, -1])
  assert.equal(filled.info, map.info)
})

test('ignores edits that would fall outside the grid and rejects invalid cell values', () => {
  assert.equal(paintGridStroke(map, { x: -3, y: -2 }, { x: -1, y: -1 }, 100), map)
  assert.equal(paintGridRegion(map, { minX: 0, maxX: 1, minY: 0, maxY: 1 }, 101), null)
})
