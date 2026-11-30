import assert from 'node:assert/strict'
import test from 'node:test'
import {
  gridLineCells,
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
